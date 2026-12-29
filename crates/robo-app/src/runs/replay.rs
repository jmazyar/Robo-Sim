//! Trying a run of a real robot again in the simulation: the simulated
//! robot starts where the real one started, and is told the same as it was,
//! at the same times, while the real run is its ghost. Only ever in the
//! simulation: a try ends at once when a real robot is connected, before it
//! tells anything.

use super::told::{Order, Told};
use super::{Runs, Tape};
use crate::panel::Files;
use crate::session::Session;
use bevy::prelude::*;
use robo_msgs::{Pose, Step, Twist};
use robo_sim::suite::Goal;
use std::sync::Arc;

/// Seconds that a try may go on after the real run's end, for a robot that
/// is slower in the simulation.
const LATER: f64 = 30.0;

const OLD: &str = "This run was recorded before runs kept what the robot was told, so it \
                   cannot be tried again.";
const DISCONNECT: &str = "Disconnect the real robot first: a try runs only in the simulation, \
                          never on a real robot.";
const OTHER_KIND: &str = "The chosen robot is of another kind than the one in this run: choose \
                          a robot like it first.";
const ENDED_REAL: &str = "The try ended, as a real robot was connected.";
const ENDED_AGAIN: &str = "The try ended, as the simulation started again.";
const ENDED_TOLD: &str = "The try ended, as the robot was told something else.";
const OVER: &str = "The try is over.";

/// A run of a real robot that is being tried in the simulation.
pub(super) struct Try {
    pub tape: Arc<Tape>,
    /// The run's name.
    pub name: String,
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
    } else if tape.arm != session.is_arm() {
        Some(OTHER_KIND)
    } else {
        None
    }
}

/// Starts to try `tape`, called `name`: the simulated robot stops, is put
/// where the real one started, and a new run is recorded of it.
pub(super) fn begin(runs: &mut Runs, session: &mut Session, tape: Arc<Tape>, name: String) {
    if cannot(&tape, session).is_some() || runs.recorder.is_some() {
        return;
    }
    session.stop();
    session.paused = false;
    if let (false, Some(first)) = (tape.arm, tape.frames.first()) {
        let [x, y, _] = first.at;
        let at = [f64::from(x), f64::from(y), f64::from(first.heading)];
        session.put(at, true);
    }
    let now = session.sim().time();
    // A try is driven by hand, from what the real robot was told.
    let drive = session.by_hand().map(super::speeds_of);
    runs.start(session, now, false, drive);
    if let Some(recorder) = &mut runs.recorder {
        recorder.tape.tried.clone_from(&name);
    }
    runs.message = format!("Trying \"{name}\" in the simulation. The ghost is the real run.");
    runs.trying = Some(Try {
        tape,
        name,
        generation: session.generation,
        start: now,
        next: 0,
        orders: session.orders,
    });
    runs.ghost = true;
    runs.in_step = true;
}

/// Tells the simulated robot what the real one was told, when it is time,
/// and ends the try when it is over, or when anything else happens.
pub(super) fn try_again(mut runs: ResMut<Runs>, mut session: ResMut<Session>, files: Res<Files>) {
    let Some(t) = &runs.trying else {
        return;
    };
    let ended = if session.is_real() {
        Some(ENDED_REAL)
    } else if session.generation != t.generation {
        Some(ENDED_AGAIN)
    } else if session.orders != t.orders {
        Some(ENDED_TOLD)
    } else if runs.recorder.is_none() {
        Some("")
    } else {
        None
    };
    if let Some(why) = ended {
        runs.end_try(files.0.folder(), why);
        return;
    }
    let into = session.sim().time() - t.start;
    let (tape, next) = (Arc::clone(&t.tape), t.next);
    let due = tape.told[next..].partition_point(|(when, _)| *when <= into);
    if due > 0 {
        for (_, told) in &tape.told[next..next + due] {
            tell(&mut session, told);
        }
        let orders = session.orders;
        if let Some(t) = &mut runs.trying {
            t.next = next + due;
            t.orders = orders;
        }
    }
    let all = next + due >= tape.told.len();
    let length = tape.length();
    let busy =
        session.goal.is_some() || session.is_moving() || session.busy() || session.queued() > 0;
    if all && into >= length && (!busy || into >= length + LATER) {
        // Nothing goes on by itself after the try.
        if busy {
            session.stop();
        } else {
            session.manual(None);
        }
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
