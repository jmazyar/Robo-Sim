//! Why a run went wrong: what its recording shows, in plain words, each at
//! the moment that it shows it. Only what the recording holds is said; when
//! it explains nothing, that is said too.

use super::told::{Told, driven_at};
use super::{BLOCKED, Doing, FAILED, Frame, Tape};

/// Seconds without progress towards a goal that count as stuck.
const STUCK: f64 = 3.0;
/// Less than this many metres is no progress: for a robot, and an arm's tool.
const LITTLE: [f32; 2] = [0.05, 0.01];
/// Closer than this to its goal, in metres, a robot or a tool is there.
pub(super) const NEAR: [f32; 2] = [0.3, 0.05];
/// Its own idea of where it stands this far off, in metres, is unsure.
const UNSURE: f32 = 0.3;
/// Seconds after a new speed until the robot should have it.
const SETTLE: f64 = 1.0;
/// Driven slower than this, in m/s, it may well stand.
const SLOW: f64 = 0.05;
/// How many times each kind of trouble is listed at most.
const MOST: usize = 4;

/// Something that the recording shows, at a moment of the run.
#[derive(Clone, Debug, PartialEq)]
pub struct Reason {
    pub t: f64,
    pub text: String,
}

/// Whether the run went wrong: a step failed, or it ended short of its goal.
pub fn went_wrong(tape: &Tape) -> bool {
    let failed = |(_, what): &(f64, String)| what.starts_with(FAILED);
    tape.events.iter().any(failed) || short(tape).is_some()
}

/// How far from its goal the run ended, if it ended short of it.
fn short(tape: &Tape) -> Option<f32> {
    let last = tape.frames.last()?;
    let off = distance(last.at, last.goal?);
    (off > NEAR[usize::from(tape.arm)]).then_some(off)
}

/// What the recording shows that may explain why the run went wrong, in
/// the order it happened.
pub fn reasons(tape: &Tape) -> Vec<Reason> {
    let mut out = Vec::new();
    failed_steps(tape, &mut out);
    stuck(tape, &mut out);
    blocked(tape, &mut out);
    held(tape, &mut out);
    slipped(tape, &mut out);
    touched(tape, &mut out);
    unsure(tape, &mut out);
    cut_off(tape, &mut out);
    // A failed step says what failed, not why.
    let explained = out.iter().any(|r| !r.text.starts_with("A step failed"));
    if let Some(off) = short(tape) {
        let text = format!("It ended {off:.2} m from its goal.");
        out.push(Reason {
            t: tape.length(),
            text,
        });
    }
    if !explained {
        let t = (tape.events.iter())
            .find(|(_, what)| what.starts_with(FAILED))
            .map_or(tape.length(), |(t, _)| *t);
        let text = "Not sure: the recording shows nothing that explains it.".to_owned();
        out.push(Reason { t, text });
    }
    out.sort_by(|a, b| a.t.total_cmp(&b.t));
    out
}

fn distance(a: [f32; 3], b: [f32; 3]) -> f32 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f32>().sqrt()
}

/// The stretches of frames, first and last, for which `on` holds, that last
/// at least `least` seconds.
fn spans(frames: &[Frame], least: f64, on: impl Fn(usize, &Frame) -> bool) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    let mut from = None;
    for (i, frame) in frames.iter().enumerate() {
        match (on(i, frame), from) {
            (true, None) => from = Some(i),
            (false, Some(first)) => {
                out.push((first, i - 1));
                from = None;
            }
            _ => {}
        }
    }
    if let Some(first) = from {
        out.push((first, frames.len() - 1));
    }
    out.retain(|(a, b)| frames[*b].t - frames[*a].t >= least - 1e-9);
    out
}

/// Adds a reason for each span, the first few, with `text` saying what
/// happened from its first frame to its last.
fn each(
    tape: &Tape,
    found: &[(usize, usize)],
    out: &mut Vec<Reason>,
    text: impl Fn(usize, usize) -> String,
) {
    for (a, b) in found.iter().take(MOST) {
        let t = tape.frames[*a].t;
        out.push(Reason {
            t,
            text: text(*a, *b),
        });
    }
    if found.len() > MOST {
        let (a, _) = found[MOST];
        let more = found.len() - MOST;
        let t = tape.frames[a].t;
        let text = format!("…and {more} more time(s) like it.");
        out.push(Reason { t, text });
    }
}

fn seconds(tape: &Tape, a: usize, b: usize) -> f64 {
    tape.frames[b].t - tape.frames[a].t
}

fn failed_steps(tape: &Tape, out: &mut Vec<Reason>) {
    for (t, what) in &tape.events {
        if let Some(why) = what.strip_prefix(FAILED) {
            let text = format!("A step failed: {why}.").replace("..", ".");
            out.push(Reason { t: *t, text });
        }
    }
}

/// Going to a goal, it got no closer for a while.
fn stuck(tape: &Tape, out: &mut Vec<Reason>) {
    let frames = &tape.frames;
    let k = usize::from(tape.arm);
    let (little, near) = (LITTLE[k], NEAR[k]);
    // Whether the robot moves less than a little over the next seconds,
    // while it has the same goal, and is not there.
    let still = |i: usize, f: &Frame| {
        let Some(goal) = f.goal else {
            return false;
        };
        if distance(f.at, goal) <= near {
            return false;
        }
        let end = frames.partition_point(|g| g.t < f.t + STUCK);
        if end >= frames.len() {
            return false;
        }
        let same = |g: &Frame| g.goal == Some(goal) && distance(g.at, f.at) < little;
        frames[i..=end].iter().all(same)
    };
    let found = spans(frames, 0.0, still);
    each(tape, &found, out, |a, b| {
        let long = seconds(tape, a, b) + STUCK;
        format!(
            "No progress for {long:.0} s while it was going to its goal: it may have been \
             stuck or blocked."
        )
    });
}

/// Its navigation found no safe way.
fn blocked(tape: &Tape, out: &mut Vec<Reason>) {
    let found = spans(&tape.frames, 0.0, |_, f| f.doing == Some(Doing::Blocked));
    each(tape, &found, out, |a, b| {
        let (from, to) = (tape.frames[a].t, tape.frames[b].t);
        let why = (tape.events.iter())
            .filter(|(t, _)| *t >= from - 0.15 && *t <= to + 0.15)
            .find_map(|(_, what)| what.strip_prefix(BLOCKED));
        let long = to - from;
        match why {
            Some(why) => format!("Its navigation found no safe way for {long:.1} s: {why}."),
            None => format!("Its navigation found no safe way to its goal for {long:.1} s."),
        }
    });
}

/// Measured speed of the frame, ahead, from what its wheels or feet said.
fn measured(f: &Frame) -> Option<f64> {
    let [ahead, aside, _] = f.moved?;
    Some(f64::from(ahead.hypot(aside)))
}

/// Driven at a set speed, its wheels or feet measured much less than it was told.
fn held(tape: &Tape, out: &mut Vec<Reason>) {
    let frames = &tape.frames;
    // When it was last told another speed.
    let since = |t: f64| {
        let before = tape.told.partition_point(|(when, _)| *when <= t);
        let speeds = tape.told[..before].iter();
        let drive = |told: &&(f64, Told)| matches!(told.1, Told::Drive(_));
        speeds.rev().find(drive).map_or(0.0, |(when, _)| *when)
    };
    let told = |f: &Frame| driven_at(&tape.told, f.t).map(|[x, y, _, _]| x.hypot(y));
    let slow = |_: usize, f: &Frame| {
        let (Some(told), Some(moved)) = (told(f), measured(f)) else {
            return false;
        };
        told >= SLOW && f.t - since(f.t) >= SETTLE && moved < 0.3 * told
    };
    let found = spans(frames, SETTLE, slow);
    each(tape, &found, out, |a, b| {
        let told = told(&frames[a]).unwrap_or_default();
        let all = frames[a..=b].iter().filter_map(measured);
        let moved = all.fold(0.0, f64::max);
        format!(
            "It was driven at {told:.2} m/s, but its wheels or feet measured at most \
             {moved:.2} m/s for {:.1} s: something held it, or its motors stalled.",
            seconds(tape, a, b)
        )
    });
}

/// In the simulation, which knows where the robot really went: its wheels
/// turned, but it hardly moved.
fn slipped(tape: &Tape, out: &mut Vec<Reason>) {
    if tape.real || tape.arm {
        return;
    }
    let frames = &tape.frames;
    let really = |i: usize| {
        let (a, b) = (i.saturating_sub(1), (i + 1).min(frames.len() - 1));
        let time = frames[b].t - frames[a].t;
        let way = distance(frames[a].at, frames[b].at);
        (time > 0.0).then_some(f64::from(way) / time)
    };
    let slip = |i: usize, f: &Frame| {
        let (Some(wheels), Some(really)) = (measured(f), really(i)) else {
            return false;
        };
        wheels >= 0.1 && really < 0.4 * wheels
    };
    let found = spans(frames, SETTLE, slip);
    each(tape, &found, out, |a, b| {
        let wheels = measured(&frames[a]).unwrap_or_default();
        format!(
            "Its wheels or feet turned as if at {wheels:.2} m/s, but it hardly moved for \
             {:.1} s: they slipped, or it pushed against something.",
            seconds(tape, a, b)
        )
    });
}

fn touched(tape: &Tape, out: &mut Vec<Reason>) {
    let found = spans(&tape.frames, 0.0, |_, f| f.touching);
    each(tape, &found, out, |a, _| {
        let [x, y, _] = tape.frames[a].at;
        format!("It touched something, at x {x:.2}, y {y:.2}.")
    });
}

/// It did not know well where it stood.
fn unsure(tape: &Tape, out: &mut Vec<Reason>) {
    let frames = &tape.frames;
    let off = spans(frames, 0.5, |_, f| f.off.is_some_and(|off| off >= UNSURE));
    each(tape, &off, out, |a, b| {
        let all = frames[a..=b].iter().filter_map(|f| f.off);
        let most = all.fold(0.0, f32::max);
        format!("It was unsure where it stood: its own idea was up to {most:.2} m off.")
    });
    let looking = spans(frames, 0.5, |_, f| f.doing == Some(Doing::Locating));
    each(tape, &looking, out, |a, b| {
        let long = seconds(tape, a, b);
        format!("It was looking for where it stands on the map, for {long:.1} s.")
    });
}

/// Nothing was heard from it, or its brain had nothing new to go by.
fn cut_off(tape: &Tape, out: &mut Vec<Reason>) {
    let frames = &tape.frames;
    let silent = spans(frames, 0.0, |_, f| f.silent);
    each(tape, &silent, out, |a, b| {
        let long = seconds(tape, a, b) + tape.every;
        format!("The connection to the robot was lost for {long:.1} s.")
    });
    let blind = |_: usize, f: &Frame| f.doing == Some(Doing::Blind) && !f.silent;
    let blind = spans(frames, 1.0, blind);
    each(tape, &blind, out, |a, b| {
        let long = seconds(tape, a, b);
        format!("Its brain had no fresh sensor data for {long:.1} s.")
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A run of a robot that goes along x at `speed` from 0, ten frames a
    /// second, towards a goal at x 5.
    fn going(seconds: f64, speed: f32) -> Tape {
        let mut tape = Tape::new("AMR", "Empty", 1, false);
        let n = (seconds * 10.0).round() as usize;
        tape.frames = (0..=n)
            .map(|i| {
                let t = i as f64 / 10.0;
                Frame {
                    t,
                    at: [speed * t as f32, 0.0, 0.0],
                    goal: Some([5.0, 0.0, 0.0]),
                    moved: Some([speed, 0.0, 0.0]),
                    doing: Some(Doing::Moving),
                    ..Frame::default()
                }
            })
            .collect();
        tape
    }

    fn texts(reasons: &[Reason]) -> String {
        let all: Vec<_> = reasons
            .iter()
            .map(|r| format!("{:.1} {}", r.t, r.text))
            .collect();
        all.join("\n")
    }

    /// Whether `all` the reasons say `text`.
    #[track_caller]
    fn has(all: &str, text: &str) {
        assert!(all.contains(text), "{all}");
    }

    #[test]
    fn a_run_that_reached_its_goal_went_right() {
        let mut tape = going(10.0, 0.5);
        assert!(!went_wrong(&tape));
        tape.frames.truncate(50);
        assert!(went_wrong(&tape), "it ended 2.5 m short");
    }

    #[test]
    fn a_robot_that_stood_still_was_stuck() {
        let mut tape = going(10.0, 0.5);
        // From 2 s on, it stays at x 1.
        for f in &mut tape.frames[20..] {
            f.at = [1.0, 0.0, 0.0];
            f.moved = Some([0.0; 3]);
        }
        tape.events
            .push((9.0, format!("{FAILED}it could not go on")));
        let reasons = reasons(&tape);
        let all = texts(&reasons);
        has(&all, "2.0 No progress for");
        has(&all, "9.0 A step failed: it could not go on.");
        has(&all, "ended 4.00 m from its goal");
        // The simulation knows that it stood: it did not slip.
        assert!(!all.contains("slipped"), "{all}");
    }

    #[test]
    fn wheels_that_turn_in_place_slipped() {
        let mut tape = going(6.0, 0.5);
        for f in &mut tape.frames[20..] {
            f.at = [1.0, 0.0, 0.0];
        }
        let all = texts(&reasons(&tape));
        has(&all, "2.1 Its wheels or feet turned as if at 0.50");
        // A real robot's place comes from its wheels: not said.
        tape.real = true;
        assert!(!texts(&reasons(&tape)).contains("slipped"));
    }

    #[test]
    fn driven_by_hand_but_held() {
        let mut tape = going(6.0, 0.0);
        for f in &mut tape.frames {
            f.goal = None;
        }
        tape.told = vec![(1.0, Told::Drive(Some([0.4, 0.0, 0.0, 0.0])))];
        let all = texts(&reasons(&tape));
        // Told at 1 s, it should have moved by 2 s.
        has(&all, "2.0 It was driven at 0.40 m/s");
    }

    #[test]
    fn touches_blocks_and_lost_connections_are_found() {
        let mut tape = going(10.0, 0.5);
        tape.real = true;
        tape.frames[30].touching = true;
        for f in &mut tape.frames[40..60] {
            f.doing = Some(Doing::Blocked);
        }
        tape.events
            .push((4.0, format!("{BLOCKED}a box is in the way")));
        for f in &mut tape.frames[70..75] {
            f.silent = true;
        }
        for f in &mut tape.frames[80..90] {
            f.off = Some(0.5);
        }
        let all = texts(&reasons(&tape));
        has(&all, "3.0 It touched something, at x 1.50");
        has(&all, "4.0 Its navigation found no safe way for 1.9 s");
        has(&all, "1.9 s: a box is in the way.");
        has(&all, "7.0 The connection to the robot was lost");
        has(&all, "8.0 It was unsure where it stood");
    }

    #[test]
    fn nothing_found_is_not_sure() {
        let mut tape = going(10.0, 0.5);
        tape.events
            .push((10.0, format!("{FAILED}it could not go on")));
        let reasons = reasons(&tape);
        assert_eq!(reasons.len(), 2, "{}", texts(&reasons));
        assert!(reasons[0].text.starts_with("A step failed"));
        assert!(reasons[1].text.starts_with("Not sure"));
    }
}
