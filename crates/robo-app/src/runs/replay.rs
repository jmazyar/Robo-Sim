//! Trying a run of a real robot again in the simulation: the simulated
//! robot of the run's name, chosen or not, starts where the real one
//! started, and is told the same as it was, at the same times, while the
//! real run is its ghost. Only ever in the simulation: a try ends at once
//! when a real robot is connected, before it tells anything.

use super::told::{Order, Told};
use super::{Runs, Tape};
use crate::panel::Files;
use crate::session::Session;
use bevy::prelude::*;
use robo_msgs::{Pose, RobotKind, Step, Twist};
use robo_sim::suite::Goal;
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
    let own = super::robot_of(tape, session)
        .filter(|&i| same_kind(tape, session, i));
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
        runs.end_try(files.0.folder(), ended.unwrap_or(""));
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
    if over {
        runs.end_try(files.0.folder(), OVER);
    }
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
