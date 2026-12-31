//! Trying a run of a real robot again in the simulation: the simulated
//! robot of the run's name, chosen or not, starts where the real one
//! started, and is told the same as it was, at the same times, while the
//! real run is its ghost. Only ever in the simulation: a try ends at once
//! when a real robot is connected, before it tells anything. While it runs,
//! and at its end, it says how far the two were apart, and how long each
//! took to reach each goal.

use super::diagnose::NEAR;
use super::told::{Order, Told};
use super::{Frame, Runs, Tape, clock};
use crate::panel::Files;
use crate::session::Session;
use bevy::prelude::{Res, ResMut};
use robo_msgs::{Pose, RobotKind, Step, Twist};
use robo_sim::suite::Goal;
use std::path::Path;
use std::sync::Arc;

/// Seconds that a try may go on after the real run's end, for a robot that
/// is slower in the simulation.
const LATER: f64 = 30.0;

const OLD: &str = "This run was recorded before runs kept what the robot was told, so it \
                   cannot be tried again.";
const DISCONNECT: &str = "Disconnect the real robot first: a try runs only in the simulation, \
                          never on a real robot.";
const OTHER_KIND: &str = "No robot of this scene by the run's name is of the run's kind, nor \
                          is the chosen robot: choose a robot like it first.";
const ENDED_REAL: &str = "The try ended, as a real robot was connected.";
const ENDED_AGAIN: &str = "The try ended, as the simulation started again.";
const ENDED_TOLD: &str = "The try ended, as the robot was told something else.";
const OVER: &str = "The try is over.";
/// Goals closer than this many metres to each other are the same goal.
const SAME_GOAL: f32 = 0.01;
/// How many goals the comparison lists at most.
const MOST_GOALS: usize = 5;

/// A run of a real robot that is being tried in the simulation.
pub(super) struct Try {
    pub tape: Arc<Tape>,
    /// The run's name.
    pub name: String,
    /// The name of the robot that tries it.
    pub robot: String,
    /// The session that it runs in.
    generation: u32,
    /// When it started, on the simulation's clock.
    start: f64,
    /// The next thing to tell, of the run's.
    next: usize,
    /// The robot's count of what it was told, after the try told it
    /// something: another count means that somebody else told it.
    orders: u32,
    /// How far apart the try and the real run were until now, and how many
    /// of the try's frames that counts.
    apart: Apart,
    compared: usize,
    /// How far apart they are now and were at most, in centimetres, as
    /// last said: said again only when it changes.
    shown: Option<(i32, i32)>,
}

/// How far apart the try and the real run were, frame by frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Apart {
    /// The most, in metres, and when, in seconds into the run.
    worst: f32,
    worst_at: f64,
    sum: f64,
    count: u32,
}

impl Apart {
    /// Counts one more moment, `t` seconds in, when they were `off` metres
    /// apart.
    fn add(&mut self, t: f64, off: f32) {
        if self.count == 0 || off > self.worst {
            self.worst = off;
            self.worst_at = t;
        }
        self.sum += f64::from(off);
        self.count += 1;
    }

    /// How far apart they were on average, in metres.
    fn mean(&self) -> Option<f64> {
        (self.count > 0).then(|| self.sum / f64::from(self.count))
    }
}

/// A goal of a run: where it was, when the robot was sent there, and how
/// many seconds it took to get there, if it did.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Leg {
    goal: [f32; 3],
    set: f64,
    took: Option<f64>,
}

/// Why `tape` cannot be tried now, if it cannot.
pub(super) fn cannot(tape: &Tape, session: &Session) -> Option<&'static str> {
    if !tape.keeps_told {
        Some(OLD)
    } else if session.is_real() {
        Some(DISCONNECT)
    } else if !same_kind(tape, session, robot_for(tape, session)) {
        Some(OTHER_KIND)
    } else {
        None
    }
}

/// The robot, by its number, that tries `tape`: the one of the run's name
/// in this scene, chosen or not, when it is of the same kind; else the
/// chosen one.
pub(super) fn robot_for(tape: &Tape, session: &Session) -> usize {
    let chosen = session.chosen();
    let own = super::robot_of(tape, session).filter(|&i| same_kind(tape, session, i));
    own.unwrap_or(chosen)
}

/// Whether the `i`th robot is an arm as the run's robot was, or is not one
/// as it was not.
fn same_kind(tape: &Tape, session: &Session, i: usize) -> bool {
    tape.arm == matches!(session.cfg_of(i).kind, RobotKind::Arm(_))
}

/// Starts to try `tape`, called `name`: the simulated robot that tries it
/// stops, is put where the real one started, and a new run is recorded of
/// it.
pub(super) fn begin(runs: &mut Runs, session: &mut Session, tape: Arc<Tape>, name: String) {
    let i = robot_for(&tape, session);
    let robot = super::name_of(session, i).to_owned();
    if cannot(&tape, session).is_some() || runs.records(&robot) {
        return;
    }
    session.paused = false;
    let now = session.sim().time();
    let orders = session.as_robot(i, |session| {
        session.stop();
        if let (false, Some(first)) = (tape.arm, tape.frames.first()) {
            let [x, y, _] = first.at;
            let at = [f64::from(x), f64::from(y), f64::from(first.heading)];
            session.put(at, true);
        }
        // A try is driven by hand, from what the real robot was told.
        let drive = session.by_hand().map(super::speeds_of);
        runs.start(session, now, false, drive);
        session.orders
    });
    if let Some(recorder) = runs.robot_mut(&robot).recorder.as_mut() {
        recorder.tape.tried.clone_from(&name);
    }
    runs.message = format!("Trying \"{name}\" in the simulation. The ghost is the real run.");
    runs.trying = Some(Try {
        tape,
        name,
        robot,
        generation: session.generation,
        start: now,
        next: 0,
        orders,
        apart: Apart::default(),
        compared: 0,
        shown: None,
    });
    runs.ghost = true;
    runs.in_step = true;
}

/// Tells the simulated robot that tries a run what the real one was told,
/// when it is time, and ends the try when it is over, or when anything else
/// happens. The robot need not be the chosen one.
pub(super) fn try_again(mut runs: ResMut<Runs>, mut session: ResMut<Session>, files: Res<Files>) {
    let Some(t) = &runs.trying else {
        return;
    };
    let i = session.index_of(&t.robot);
    let ended = if session.is_real() {
        Some(ENDED_REAL)
    } else if session.generation != t.generation || i.is_none() {
        Some(ENDED_AGAIN)
    } else if i.is_some_and(|i| session.orders_of(i) != t.orders) {
        Some(ENDED_TOLD)
    } else if !runs.records(&t.robot) {
        Some("")
    } else {
        None
    };
    let (Some(i), None) = (i, ended) else {
        finish(&mut runs, files.0.folder(), ended.unwrap_or(""));
        return;
    };
    let into = session.sim().time() - t.start;
    let (tape, next) = (Arc::clone(&t.tape), t.next);
    let due = tape.told[next..].partition_point(|(when, _)| *when <= into);
    let all = next + due >= tape.told.len();
    let length = tape.length();
    let (orders, over) = session.as_robot(i, |session| {
        for (_, told) in &tape.told[next..next + due] {
            tell(session, told);
        }
        let busy =
            session.goal.is_some() || session.is_moving() || session.busy() || session.queued() > 0;
        let over = all && into >= length && (!busy || into >= length + LATER);
        // Nothing goes on by itself after the try.
        if over && busy {
            session.stop();
        } else if over {
            session.manual(None);
        }
        (session.orders, over)
    });
    if due > 0
        && let Some(t) = &mut runs.trying
    {
        t.next = next + due;
        t.orders = orders;
    }
    compare_new(&mut runs);
    if over {
        finish(&mut runs, files.0.folder(), OVER);
    }
}

/// Ends the try for the reason `why`, and says how it compares with the
/// real run: its saved run keeps that among its events too.
pub(super) fn finish(runs: &mut Runs, data: &Path, why: &str) {
    compare_new(runs);
    let Some(t) = &runs.trying else {
        return;
    };
    let recorder = runs
        .robots
        .get_mut(&t.robot)
        .and_then(|r| r.recorder.as_mut());
    let mut lines = Vec::new();
    if let Some(tape) = recorder.map(|r| &mut r.tape) {
        lines = summary(&t.apart, &legs(&t.tape), &legs(tape));
        let end = tape.length();
        for line in &lines {
            tape.events.push((end, line.clone()));
        }
    }
    if !why.is_empty() {
        lines.push(why.to_owned());
    }
    runs.end_try(data, &lines.join("\n"));
}

/// Compares the frames of the try recorded since it last did with the real
/// run at the same moments, and says how far apart they are now, when that
/// changed: a few frames at most each time.
fn compare_new(runs: &mut Runs) {
    let Some(t) = &mut runs.trying else {
        return;
    };
    let recorder = runs.robots.get(&t.robot).and_then(|r| r.recorder.as_ref());
    let Some(tape) = recorder.map(|r| &r.tape) else {
        return;
    };
    let new = tape.frames.get(t.compared..).unwrap_or_default();
    let mut now = None;
    for frame in new {
        now = apart_at(&t.tape, frame);
        if let Some(off) = now {
            t.apart.add(frame.t, off);
        }
    }
    t.compared = tape.frames.len();
    let Some(now) = now else {
        return;
    };
    let centimetres = |m: f32| (m * 100.0).round() as i32;
    let shown = (centimetres(now), centimetres(t.apart.worst));
    if t.shown != Some(shown) {
        t.shown = Some(shown);
        let worst = t.apart.worst;
        runs.message = format!(
            "Trying \"{}\" in the simulation. The ghost is the real run. Now {now:.2} m \
             apart, at most {worst:.2} m.",
            t.name
        );
    }
}

/// Where the robot of `tape` was at `t`, between two frames: or an arm's
/// tool point.
fn at_time(tape: &Tape, t: f64) -> Option<[f32; 3]> {
    let (a, b, share) = tape.span(t)?;
    let (a, b) = (tape.frames[a].at, tape.frames[b].at);
    Some([0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * share))
}

/// How far apart, in metres, the try's `frame` is from where the robot of
/// the real run was at the same moment: on the floor, or in space for an
/// arm's tool.
fn apart_at(real: &Tape, frame: &Frame) -> Option<f32> {
    let then = at_time(real, frame.t)?;
    Some(distance(then, frame.at, real.arm))
}

/// How far `a` is from `b`, in metres: on the floor, or in space for an
/// arm's tool.
fn distance(a: [f32; 3], b: [f32; 3], arm: bool) -> f32 {
    let flat = (a[0] - b[0]).hypot(a[1] - b[1]);
    match arm {
        true => flat.hypot(a[2] - b[2]),
        false => flat,
    }
}

/// The goals of a run, in order, and how long the robot took to get close
/// to each one.
fn legs(tape: &Tape) -> Vec<Leg> {
    let near = NEAR[usize::from(tape.arm)];
    let mut out: Vec<Leg> = Vec::new();
    for frame in &tape.frames {
        if let Some(goal) = frame.goal {
            let same = out
                .last()
                .is_some_and(|l| distance(l.goal, goal, true) < SAME_GOAL);
            if !same {
                out.push(Leg {
                    goal,
                    set: frame.t,
                    took: None,
                });
            }
        }
        if let Some(leg) = out.last_mut().filter(|l| l.took.is_none())
            && distance(frame.at, leg.goal, tape.arm) <= near
        {
            leg.took = Some(frame.t - leg.set);
        }
    }
    out
}

/// How the try compared with the real run, in a few short lines: how far
/// apart they were, and how long each took to reach each goal.
fn summary(apart: &Apart, real: &[Leg], tried: &[Leg]) -> Vec<String> {
    let mut lines = Vec::new();
    if let Some(mean) = apart.mean() {
        let (worst, when) = (apart.worst, clock(apart.worst_at));
        lines.push(format!(
            "Compared with the real run: at most {worst:.2} m apart, at {when}, and \
             {mean:.2} m on average."
        ));
    }
    let took = |leg: Option<&Leg>| match leg.and_then(|l| l.took) {
        Some(seconds) => format!("{seconds:.1} s"),
        None => "not reached".to_owned(),
    };
    let goals = real.len().max(tried.len());
    for n in 0..goals.min(MOST_GOALS) {
        let (a, b) = (real.get(n), tried.get(n));
        let mut line = format!(
            "Goal {}: real robot {}, simulation {}",
            n + 1,
            took(a),
            took(b)
        );
        if let (Some(a), Some(b)) = (a.and_then(|l| l.took), b.and_then(|l| l.took)) {
            let by = b - a;
            if by.abs() >= 0.05 {
                let which = if by > 0.0 { "slower" } else { "faster" };
                line.push_str(&format!(" ({:.1} s {which})", by.abs()));
            }
        }
        line.push('.');
        lines.push(line);
    }
    if goals > MOST_GOALS {
        lines.push(format!("And {} more goals.", goals - MOST_GOALS));
    }
    lines
}

/// Tells the simulated robot `told`, as the real one was told it.
fn tell(session: &mut Session, told: &Told) {
    match told {
        Told::Steps(orders) => {
            let goals: Vec<Goal> = orders.iter().filter_map(Order::goal).collect();
            if let [one] = goals[..] {
                session.go_to(one);
            } else {
                session.mission = goals;
                session.run_mission();
            }
        }
        Told::Then(orders) => {
            for goal in orders.iter().filter_map(Order::goal) {
                session.then(goal);
            }
        }
        Told::Go(position, orientation) => {
            let pose = Pose {
                position: *position,
                orientation: *orientation,
            };
            session.run_steps(vec![Step::Go(pose)]);
        }
        Told::Drive(Some([ahead, aside, up, turn])) => {
            let twist = Twist {
                linear: [*ahead, *aside, *up],
                angular: [0.0, 0.0, *turn],
            };
            session.manual(Some(twist));
        }
        Told::Drive(None) => session.manual(None),
        Told::Stop => session.stop(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A run of a robot that goes along x at `speed` from 0, ten frames a
    /// second for `seconds`, with the goal `goal(t)` at each moment.
    fn going(seconds: f64, speed: f32, goal: impl Fn(f64) -> Option<[f32; 3]>) -> Tape {
        let mut tape = Tape::new("AMR", "Empty", 1, false);
        let n = (seconds * 10.0).round() as usize;
        tape.frames = (0..=n)
            .map(|i| {
                let t = i as f64 / 10.0;
                Frame {
                    t,
                    at: [speed * t as f32, 0.0, 0.0],
                    goal: goal(t),
                    ..Frame::default()
                }
            })
            .collect();
        tape
    }

    fn to_one(_: f64) -> Option<[f32; 3]> {
        Some([1.0, 0.0, 0.0])
    }

    #[test]
    fn each_goal_is_timed_from_when_it_was_set() {
        let goal = |t: f64| match t < 3.0 {
            true => Some([1.0, 0.0, 0.0]),
            false => Some([2.0, 0.0, 0.0]),
        };
        let found = legs(&going(5.0, 0.4, goal));
        assert_eq!(found.len(), 2);
        // Within 0.3 m of x 1 at x 0.72, at 1.8 s.
        assert!((found[0].took.unwrap() - 1.8).abs() < 1e-6);
        // Set at 3 s, within 0.3 m of x 2 at x 1.72, at 4.3 s.
        assert!((found[1].set - 3.0).abs() < 1e-6);
        assert!((found[1].took.unwrap() - 1.3).abs() < 1e-6);
        // A goal that it never got close to.
        let far = |_: f64| Some([9.0, 0.0, 0.0]);
        assert_eq!(legs(&going(2.0, 0.4, far))[0].took, None);
    }

    #[test]
    fn the_real_run_is_found_between_its_frames() {
        let mut real = Tape::new("AMR", "Empty", 1, false);
        real.frames = [(0.0, 0.0), (1.0, 2.0)]
            .map(|(t, x)| Frame {
                t,
                at: [x, 0.0, 0.0],
                ..Frame::default()
            })
            .into();
        let at = at_time(&real, 0.25).unwrap();
        assert!((at[0] - 0.5).abs() < 1e-6);
        // After its end, where it stopped.
        assert!((at_time(&real, 9.0).unwrap()[0] - 2.0).abs() < 1e-6);
        // An arm's tool counts up and down too; a robot only on the floor.
        assert!((distance([0.0; 3], [3.0, 0.0, 4.0], true) - 5.0).abs() < 1e-6);
        assert!((distance([0.0; 3], [3.0, 0.0, 4.0], false) - 3.0).abs() < 1e-6);
    }

    #[test]
    fn a_slower_try_is_compared_with_the_real_run() {
        let real = going(3.0, 0.4, to_one);
        let tried = going(3.0, 0.3, to_one);
        let mut apart = Apart::default();
        for frame in &tried.frames {
            apart.add(frame.t, apart_at(&real, frame).unwrap());
        }
        // 0.1 m further apart each second.
        assert!((apart.worst - 0.3).abs() < 1e-5);
        assert!((apart.worst_at - 3.0).abs() < 1e-6);
        assert!((apart.mean().unwrap() - 0.15).abs() < 1e-5);
        let lines = summary(&apart, &legs(&real), &legs(&tried));
        let first = "Compared with the real run: at most 0.30 m apart, at 0:03, and 0.15 m on \
                     average.";
        assert_eq!(lines[0], first);
        let second = "Goal 1: real robot 1.8 s, simulation 2.4 s (0.6 s slower).";
        assert_eq!(lines[1], second);
        assert_eq!(lines.len(), 2);
    }

    #[test]
    fn goals_not_reached_and_many_goals_are_said_briefly() {
        let leg = |took| Leg {
            goal: [0.0; 3],
            set: 0.0,
            took,
        };
        let real = vec![leg(Some(2.0)); 7];
        let tried = vec![leg(None)];
        let lines = summary(&Apart::default(), &real, &tried);
        // Nothing to say how far apart before a frame was compared.
        assert_eq!(
            lines[0],
            "Goal 1: real robot 2.0 s, simulation not reached."
        );
        assert_eq!(
            lines[1],
            "Goal 2: real robot 2.0 s, simulation not reached."
        );
        assert_eq!(lines.len(), MOST_GOALS + 1);
        assert_eq!(lines[MOST_GOALS], "And 2 more goals.");
    }
}
