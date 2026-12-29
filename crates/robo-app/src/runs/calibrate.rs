//! Matching the simulation to a real robot, from a run in which it was
//! driven at set speeds, by hand or by a program: how long it takes to
//! answer, how quickly it speeds up, and whether it goes farther or turns
//! more than it is told. Any robot that drives counts, whichever way it is
//! driven: ahead, sideways or up. The numbers go into `[motors]` of the
//! robot's file, which the simulation reads.

use super::told::{Told, driven_at};
use super::{Frame, Tape};
use crate::files::write_atomic;
use robo_msgs::{Motors, RobotConfig};
use std::f64::consts::{PI, TAU};
use std::path::Path;

/// Seconds after a new speed until the robot holds it.
const SETTLE: f64 = 1.5;
/// The shares of a new speed between which the robot's speeding up is
/// timed.
const LOW: f64 = 0.3;
const HIGH: f64 = 0.7;
/// Speeding up quicker than this, in seconds from `LOW` to `HIGH`, is more
/// than ten frames a second can show.
const QUICKEST: f64 = 0.15;

const ARM: &str = "Arms are not matched this way: it needs a robot that drives.";
const NO_DRIVING: &str = "This run has no driving at set speeds to measure. Record a run while \
                          you drive the robot, by hand or with a program: from standing, a few \
                          seconds at a time, ahead and turning.";
const TOO_LITTLE: &str = "The driving in this run was too short or too slow to measure. Drive \
                          from standing for a few seconds at a time, at least a tenth of its \
                          top speed.";

/// A number measured several times: how much, and how far the times
/// differed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Estimate {
    /// The mean.
    pub value: f64,
    /// The standard deviation.
    pub spread: f64,
    pub samples: usize,
}

impl Estimate {
    fn of(values: &[f64]) -> Option<Self> {
        if values.is_empty() {
            return None;
        }
        let n = values.len() as f64;
        let mean = values.iter().sum::<f64>() / n;
        let square = values.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / n;
        Some(Self {
            value: mean,
            spread: square.sqrt(),
            samples: values.len(),
        })
    }

    /// How sure the number is, in words, where a spread of `close` is
    /// small.
    pub fn sure(&self, close: f64) -> &'static str {
        if self.samples >= 3 && self.spread <= close {
            "sure"
        } else if self.samples >= 2 && self.spread <= 2.0 * close {
            "fairly sure"
        } else {
            "not sure"
        }
    }
}

/// What a run shows of how the robot answers.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Match {
    /// Seconds from a command until the robot starts to move.
    pub delay: Option<Estimate>,
    /// How quickly it speeds up, in m/s per second, whichever way it goes.
    pub speed_up: Option<Estimate>,
    /// It sped up quicker than ten frames a second can show.
    pub quick: bool,
    /// How far it goes for each metre that it is told, and how much it
    /// turns for each turn.
    pub ahead: Option<Estimate>,
    pub turn: Option<Estimate>,
}

impl Match {
    /// `motors` with what was measured, within what a robot file takes: the
    /// rest stays as it is.
    pub fn apply(&self, mut motors: Motors) -> Motors {
        if let Some(delay) = self.delay {
            motors.response_delay = round(delay.value.clamp(0.0, 5.0));
        }
        if let Some(speed_up) = self.speed_up {
            motors.speed_up = round(speed_up.value.clamp(0.1, 50.0));
        }
        if let Some(ahead) = self.ahead {
            motors.speed_scale = round(ahead.value.clamp(0.1, 2.0));
        }
        if let Some(turn) = self.turn {
            motors.turn_scale = round(turn.value.clamp(0.1, 2.0));
        }
        motors
    }
}

/// To three decimals, as the robot file keeps it.
fn round(value: f64) -> f64 {
    (value * 1000.0).round() / 1000.0
}

/// Writes `motors` into `[motors]` of the robot file `file`. The rest of the
/// file stays as it is.
pub fn write(file: &Path, motors: &Motors) -> anyhow::Result<()> {
    let mut text = std::fs::read_to_string(file)?;
    for (key, value) in [
        ("response_delay", motors.response_delay),
        ("speed_up", motors.speed_up),
        ("speed_scale", motors.speed_scale),
        ("turn_scale", motors.turn_scale),
    ] {
        text = RobotConfig::change(&text, "motors", key, &format!("{value:.3}"))?;
    }
    write_atomic(file, text)?;
    Ok(())
}

/// Measures how the robot answered while it was driven at set speeds in
/// `tape`, or says why it cannot.
pub fn measure(tape: &Tape) -> Result<Match, &'static str> {
    if tape.arm {
        return Err(ARM);
    }
    let told = &tape.told;
    let driving = |i: &usize| matches!(told[*i].1, Told::Drive(Some(_)));
    let starts: Vec<usize> = (0..told.len()).filter(driving).collect();
    if starts.is_empty() {
        return Err(NO_DRIVING);
    }
    let frames = &tape.frames;
    let speeds = speeds(frames);
    let (mut ahead, mut turn) = (Vec::new(), Vec::new());
    for &i in &starts {
        let (t0, Told::Drive(Some(c))) = &told[i] else {
            continue;
        };
        let t1 = told.get(i + 1).map_or(tape.length(), |(t, _)| *t);
        // Up to the frame before it was told another speed.
        let (from, to) = (t0 + SETTLE, t1 - 0.15);
        ahead.extend(ratio(frames, &speeds, [from, to], c, false));
        turn.extend(ratio(frames, &speeds, [from, to], c, true));
    }
    let ahead = Estimate::of(&ahead);
    let scale = ahead.map_or(1.0, |e| e.value);
    let (mut delays, mut rates, mut quick) = (Vec::new(), Vec::new(), false);
    for &i in &starts {
        if let Some((delay, rate)) = start(frames, &speeds, told, i, scale) {
            delays.push(delay);
            match rate {
                Some(rate) => rates.push(rate),
                None => quick = true,
            }
        }
    }
    let found = Match {
        delay: Estimate::of(&delays),
        speed_up: Estimate::of(&rates),
        quick,
        ahead,
        turn: Estimate::of(&turn),
    };
    if found == Match::default() {
        return Err(TOO_LITTLE);
    }
    Ok(found)
}

/// How fast the robot went at each frame, from where it was a frame before
/// and a frame after: ahead, sideways and up in m/s, and turning in rad/s,
/// as it is told. None at the ends, and across gaps.
fn speeds(frames: &[Frame]) -> Vec<Option<[f64; 4]>> {
    let at = |i: usize| {
        let (a, b) = (frames.get(i.checked_sub(1)?)?, frames.get(i + 1)?);
        let time = b.t - a.t;
        if time <= 0.0 || time > 0.5 {
            return None;
        }
        let dx = f64::from(b.at[0] - a.at[0]);
        let dy = f64::from(b.at[1] - a.at[1]);
        let up = f64::from(b.at[2] - a.at[2]) / time;
        let (sin, cos) = f64::from(frames[i].heading).sin_cos();
        let ahead = (dx * cos + dy * sin) / time;
        let aside = (dy * cos - dx * sin) / time;
        let turn = wrap(f64::from(b.heading - a.heading)) / time;
        Some([ahead, aside, up, turn])
    };
    (0..frames.len()).map(at).collect()
}

/// How fast the robot was told to go, ahead, sideways and up together, in
/// m/s.
fn length(told: &[f64; 4]) -> f64 {
    told[0].hypot(told[1]).hypot(told[2])
}

/// How fast the robot went the way that it was told to go, in m/s.
fn along(went: &[f64; 4], told: &[f64; 4]) -> f64 {
    let dot = went[0] * told[0] + went[1] * told[1] + went[2] * told[2];
    dot / length(told).max(1e-9)
}

/// An angle from -π to π.
fn wrap(angle: f64) -> f64 {
    (angle + PI).rem_euclid(TAU) - PI
}

/// How fast the robot went for each m/s, or with `turning` each rad/s,
/// that it was told, while it held the speed `told` from `from` to `to`.
/// None for too few frames, or a speed too slow to tell.
fn ratio(
    frames: &[Frame],
    speeds: &[Option<[f64; 4]>],
    [from, to]: [f64; 2],
    told: &[f64; 4],
    turning: bool,
) -> Option<f64> {
    let (speed, least) = match turning {
        true => (told[3], 0.1),
        false => (length(told), 0.05),
    };
    if speed.abs() < least {
        return None;
    }
    let a = frames.partition_point(|f| f.t < from);
    let b = frames.partition_point(|f| f.t <= to);
    let went = speeds.get(a..b)?.iter().flatten();
    let went: Vec<f64> = match turning {
        true => went.map(|s| s[3]).collect(),
        false => went.map(|s| along(s, told)).collect(),
    };
    if went.len() < 3 {
        return None;
    }
    Some(went.iter().sum::<f64>() / (went.len() as f64 * speed))
}

/// How long the robot took to answer the `i`th thing it was told, a speed
/// from standing, and how quickly it sped up, if that shows: it was told to
/// go on from standing, ahead, sideways or up, held the speed a while, and
/// goes `scale` times as fast as told.
fn start(
    frames: &[Frame],
    speeds: &[Option<[f64; 4]>],
    told: &[(f64, Told)],
    i: usize,
    scale: f64,
) -> Option<(f64, Option<f64>)> {
    let (t0, Told::Drive(Some(c))) = &told[i] else {
        return None;
    };
    let (t0, c) = (*t0, *c);
    let before = driven_at(told, t0 - 1e-6).map_or(0.0, |v| length(&v));
    let t1 = told.get(i + 1).map_or(f64::INFINITY, |(t, _)| *t);
    if length(&c) < 0.1 || before >= 0.02 || t1 - t0 < 1.0 {
        return None;
    }
    let first = frames.partition_point(|f| f.t < t0);
    // It stood when it was told.
    let then = first
        .checked_sub(1)
        .and_then(|j| speeds.get(j).copied().flatten());
    if !then.is_some_and(|s| length(&s) < 0.03) {
        return None;
    }
    let target = scale * length(&c);
    // When it first went at this share of the new speed, between frames.
    let cross = |share: f64| {
        let level = share * target;
        let mut last: Option<(f64, f64)> = None;
        let during = frames.iter().zip(speeds).skip(first.saturating_sub(1));
        for (f, s) in during.take_while(|(f, _)| f.t <= t1) {
            let Some(s) = s else {
                last = None;
                continue;
            };
            let s = along(s, &c);
            if s >= level {
                return Some(match last {
                    Some((t, was)) if was < level => t + (level - was) / (s - was) * (f.t - t),
                    _ => f.t,
                });
            }
            last = Some((f.t, s));
        }
        None
    };
    let (low, high) = (cross(LOW)?, cross(HIGH)?);
    let gap = high - low;
    let rate = (gap >= QUICKEST).then_some((HIGH - LOW) * target / gap);
    // It sped up evenly: it started that much before `low`.
    let delay = (low - t0 - LOW / (HIGH - LOW) * gap).max(0.0);
    Some((delay, rate))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A run of a robot that answers `delay` seconds late, speeds up and
    /// turns faster at `rate` m/s² and 5 rad/s², and goes `scale` times
    /// as far and turns `turn` times as much as told, driven by hand as
    /// `told` says.
    fn driven(told: Vec<(f64, Told)>, delay: f64, rate: f64, scale: f64, turn: f64) -> Tape {
        let mut tape = Tape::new("AMR", "Empty", 1, false);
        let (mut x, mut y, mut heading, mut v, mut w) = (0.0, 0.0, 0.0f64, 0.0, 0.0);
        let dt = 0.001;
        for step in 0..=30_000u32 {
            let t = f64::from(step) * dt;
            if step.is_multiple_of(100) {
                tape.frames.push(Frame {
                    t,
                    at: [x as f32, y as f32, 0.0],
                    heading: wrap(heading) as f32,
                    ..Frame::default()
                });
            }
            let wanted = driven_at(&told, t - delay).unwrap_or_default();
            let (to_v, to_w) = (scale * wanted[0], turn * wanted[3]);
            v += f64::clamp(to_v - v, -rate * dt, rate * dt);
            w += f64::clamp(to_w - w, -5.0 * dt, 5.0 * dt);
            heading += w * dt;
            x += v * heading.cos() * dt;
            y += v * heading.sin() * dt;
        }
        tape.told = told;
        tape
    }

    fn drive(ahead: f64, turn: f64) -> Told {
        Told::Drive(Some([ahead, 0.0, 0.0, turn]))
    }

    #[test]
    fn how_the_robot_answers_is_measured() {
        let told = vec![
            (1.0, drive(0.5, 0.0)),
            (5.0, Told::Drive(None)),
            (7.0, drive(0.4, 0.0)),
            (11.0, Told::Drive(None)),
            (13.0, drive(-0.5, 0.0)),
            (16.0, Told::Stop),
            (18.0, drive(0.0, 1.0)),
            (22.0, Told::Drive(None)),
            (24.0, drive(0.5, 0.5)),
            (28.0, Told::Drive(None)),
        ];
        let tape = driven(told, 0.3, 1.0, 1.1, 0.9);
        let found = measure(&tape).expect("measured");
        let close = |e: Option<Estimate>, value: f64, off: f64| {
            let e = e.expect("an estimate");
            assert!((e.value - value).abs() <= off, "{e:?}, not {value}");
            e
        };
        let delay = close(found.delay, 0.3, 0.06);
        assert_eq!(delay.samples, 4);
        assert_eq!(delay.sure(0.05), "sure");
        close(found.speed_up, 1.0, 0.2);
        assert!(!found.quick);
        close(found.ahead, 1.1, 0.03);
        close(found.turn, 0.9, 0.05);
        let mut only_ahead = found.clone();
        only_ahead.turn = None;
        let motors = only_ahead.apply(Motors {
            turn_scale: 0.8,
            ..Motors::default()
        });
        assert!((motors.speed_scale - 1.1).abs() < 0.03, "{motors:?}");
        assert!((motors.response_delay - 0.3).abs() < 0.06, "{motors:?}");
        // What was not measured stays.
        assert_eq!(motors.turn_scale, 0.8);
        // Into a robot file, and back.
        let name = format!("robo-motors-{}", std::process::id());
        let folder = std::env::temp_dir().join(name);
        std::fs::create_dir_all(&folder).unwrap();
        let file = folder.join("amr.toml");
        let amr = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots/amr.toml");
        std::fs::copy(&amr, &file).unwrap();
        write(&file, &motors).unwrap();
        let back = RobotConfig::load(&file).unwrap();
        assert_eq!(back.motors, motors);
        assert_eq!(back.name, RobotConfig::load(&amr).unwrap().name);
        std::fs::remove_dir_all(&folder).unwrap();
    }

    /// A run of a robot that faces along x, answers `delay` seconds late,
    /// speeds up at `rate` m/s² each way and goes `scale` times as fast as
    /// told: one that steps sideways, or a drone that climbs.
    fn moved(told: Vec<(f64, Told)>, delay: f64, rate: f64, scale: f64) -> Tape {
        let mut tape = Tape::new("Drone", "Empty", 1, false);
        let (mut at, mut v) = ([0.0f64; 3], [0.0f64; 3]);
        let dt = 0.001;
        for step in 0..=20_000u32 {
            let t = f64::from(step) * dt;
            if step.is_multiple_of(100) {
                tape.frames.push(Frame {
                    t,
                    at: at.map(|p| p as f32),
                    ..Frame::default()
                });
            }
            let wanted = driven_at(&told, t - delay).unwrap_or_default();
            for ((v, p), w) in v.iter_mut().zip(at.iter_mut()).zip(wanted) {
                *v += f64::clamp(scale * w - *v, -rate * dt, rate * dt);
                *p += *v * dt;
            }
        }
        tape.told = told;
        tape
    }

    #[test]
    fn sideways_and_up_count_too() {
        let told = vec![
            (1.0, Told::Drive(Some([0.0, 0.0, 0.6, 0.0]))),
            (5.0, Told::Drive(None)),
            (7.0, Told::Drive(Some([0.0, -0.6, 0.0, 0.0]))),
            (11.0, Told::Drive(None)),
            (13.0, Told::Drive(Some([0.0, 0.0, -0.6, 0.0]))),
            (17.0, Told::Drive(None)),
        ];
        let tape = moved(told, 0.2, 1.0, 0.9);
        let found = measure(&tape).expect("measured");
        let close = |e: Option<Estimate>, value: f64, off: f64| {
            let e = e.expect("an estimate");
            assert!((e.value - value).abs() <= off, "{e:?}, not {value}");
        };
        close(found.delay, 0.2, 0.06);
        close(found.speed_up, 1.0, 0.2);
        close(found.ahead, 0.9, 0.03);
        assert_eq!(found.turn, None);
        assert!(found.apply(Motors::default()).speed_up > 0.5);
    }

    #[test]
    fn a_robot_that_speeds_up_at_once_is_quick() {
        let told = vec![(1.0, drive(0.5, 0.0)), (4.0, Told::Drive(None))];
        let tape = driven(told, 0.0, 100.0, 1.0, 1.0);
        let found = measure(&tape).expect("measured");
        assert!(found.quick);
        assert_eq!(found.speed_up, None);
        let delay = found.delay.expect("a delay");
        assert!(delay.value < 0.06, "{delay:?}");
        // Once is not enough to be sure.
        assert_eq!(delay.sure(0.05), "not sure");
    }

    #[test]
    fn without_driving_nothing_is_measured() {
        let tape = driven(vec![(1.0, Told::Stop)], 0.0, 1.0, 1.0, 1.0);
        assert_eq!(measure(&tape), Err(NO_DRIVING));
        let mut short = driven(vec![(1.0, drive(0.5, 0.0))], 0.0, 1.0, 1.0, 1.0);
        short.frames.truncate(15);
        assert_eq!(measure(&short), Err(TOO_LITTLE));
        let mut arm = Tape::new("Arm", "Empty", 1, true);
        arm.told = vec![(1.0, drive(0.5, 0.0))];
        assert_eq!(measure(&arm), Err(ARM));
    }
}
