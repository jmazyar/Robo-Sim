//! What the robot was told during a run: its steps, goals given another way,
//! driving by hand, and stops. Kept in the run, to tell the simulated robot
//! the same again, at the same times.

use robo_msgs::{Pose, ToolName, Words};
use robo_sim::suite::{Goal, Hand, Posture};
use serde::{Deserialize, Serialize};

/// One step, as a run keeps it: the same as a step of the panel's steps.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Order {
    At([f64; 3]),
    /// A place to stand, facing this many degrees there.
    Facing([f64; 3], f64),
    /// An arm's tool along a straight line.
    Line([f64; 3]),
    /// The tool of the arm with this name, one beside the robot's first,
    /// along a straight line.
    LineOf([f64; 3], String),
    /// Closes the gripper, or turns the tool on, if true.
    Grip(bool),
    Tool(String),
    Wait(f64),
    Say(String),
    Find(String),
    /// Goes this many metres in front of the thing so called, facing it.
    Approach(String, f64),
    /// The 3D model's body pose of this name.
    Body(String),
    /// Sits down if true, stands up if false.
    Sit(bool),
    Pose(String),
}

impl Order {
    pub fn of(goal: &Goal) -> Self {
        match *goal {
            Goal::At(at) => Order::At(at),
            Goal::Facing { at, heading } => Order::Facing(at, heading),
            Goal::Line { line, arm: None } => Order::Line(line),
            Goal::Line {
                line,
                arm: Some(arm),
            } => Order::LineOf(line, arm.to_string()),
            Goal::Hand(hand) => Order::Grip(matches!(hand, Hand::Close)),
            Goal::Tool { tool } => Order::Tool(tool.to_string()),
            Goal::Wait { wait } => Order::Wait(wait),
            Goal::Say { say } => Order::Say(say.to_string()),
            Goal::Find { find } => Order::Find(find.to_string()),
            Goal::Approach { approach, distance } => {
                Order::Approach(approach.to_string(), distance)
            }
            Goal::Body { body } => Order::Body(body.to_string()),
            Goal::Posture(posture) => Order::Sit(matches!(posture, Posture::Sit)),
            Goal::Pose { pose } => Order::Pose(pose.to_string()),
        }
    }

    /// The step again. None for one that a file changed so that it makes
    /// none, such as a name that is too long.
    pub fn goal(&self) -> Option<Goal> {
        let goal = match self {
            Order::At(at) => Goal::At(*at),
            Order::Facing(at, heading) => Goal::Facing {
                at: *at,
                heading: *heading,
            },
            Order::Line(line) => Goal::Line {
                line: *line,
                arm: None,
            },
            Order::LineOf(line, arm) => Goal::Line {
                line: *line,
                arm: Some(Words::new(arm).ok()?),
            },
            Order::Grip(true) => Goal::Hand(Hand::Close),
            Order::Grip(false) => Goal::Hand(Hand::Open),
            Order::Tool(tool) => Goal::Tool {
                tool: ToolName::new(tool).ok()?,
            },
            Order::Wait(wait) => Goal::Wait { wait: *wait },
            Order::Say(say) => Goal::Say {
                say: Words::new(say).ok()?,
            },
            Order::Find(find) => Goal::Find {
                find: Words::new(find).ok()?,
            },
            Order::Approach(thing, distance) => Goal::Approach {
                approach: Words::new(thing).ok()?,
                distance: *distance,
            },
            Order::Body(body) => Goal::Body {
                body: Words::new(body).ok()?,
            },
            Order::Sit(true) => Goal::Posture(Posture::Sit),
            Order::Sit(false) => Goal::Posture(Posture::Stand),
            Order::Pose(pose) => Goal::Pose {
                pose: Words::new(pose).ok()?,
            },
        };
        Some(goal)
    }

    /// Where the step goes, if it goes somewhere.
    pub fn point(&self) -> Option<[f64; 3]> {
        match self {
            Order::At(at) | Order::Facing(at, _) | Order::Line(at) | Order::LineOf(at, _) => {
                Some(*at)
            }
            _ => None,
        }
    }
}

/// Something that the robot was told.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Told {
    /// These steps, one after the other, instead of what it did.
    Steps(Vec<Order>),
    /// These steps after those that it had.
    Then(Vec<Order>),
    /// To go to this pose, given another way, such as by a route or a
    /// program: x, y and z, and the rotation as x, y, z and w.
    Go([f64; 3], [f64; 4]),
    /// To drive at this speed, by hand or by a program: ahead, sideways and
    /// up in m/s, and turning in rad/s. None when it was let go.
    Drive(Option<[f64; 4]>),
    Stop,
}

impl Told {
    /// What it was told, in a few words, for the list of a run's events.
    pub fn text(&self) -> String {
        match self {
            Told::Steps(orders) if orders.len() == 1 => "Told one step".to_owned(),
            Told::Steps(orders) => format!("Told {} steps", orders.len()),
            Told::Then(orders) => format!("Told {} more step(s)", orders.len()),
            Told::Go([x, y, z], _) => format!("Sent to x {x:.2}, y {y:.2}, z {z:.2}"),
            Told::Drive(Some([ahead, aside, up, turn])) => {
                let ahead = ahead.hypot(*aside).hypot(*up);
                format!("Driven at {ahead:.2} m/s, turning {turn:.2} rad/s")
            }
            Told::Drive(None) => "Let go".to_owned(),
            Told::Stop => "Stopped".to_owned(),
        }
    }
}

/// What can be seen of the robot now, to find out what it was told.
pub struct Seen<'a> {
    /// Counts up each time it is told something, or stopped.
    pub orders: u32,
    pub goal: Option<Pose>,
    pub mission: &'a [Goal],
    /// How fast it is driven, by hand or by a program, if it is.
    pub drive: Option<[f64; 4]>,
}

/// Finds out what the robot is told, from how it changes.
#[derive(Default)]
pub struct Listener {
    orders: u32,
    goal: Option<Pose>,
    mission: Vec<Order>,
    drive: Option<[f64; 4]>,
}

impl Listener {
    /// Starts from what the robot does now, and what it was told for that,
    /// if it was told something: a run that started by itself starts when
    /// the robot is sent somewhere.
    pub fn new(seen: &Seen) -> (Self, Option<Told>) {
        let mission: Vec<Order> = seen.mission.iter().map(Order::of).collect();
        let now = match (seen.drive, seen.goal) {
            (Some(speed), _) => Some(Told::Drive(Some(speed))),
            (None, Some(goal)) => {
                // The steps go there first: it does the steps.
                let first = mission.iter().find_map(Order::point);
                let near = |p: [f64; 3]| (0..3).all(|k| (p[k] - goal.position[k]).abs() < 1e-6);
                match first {
                    Some(point) if near(point) => Some(Told::Steps(mission.clone())),
                    _ => Some(Told::Go(goal.position, goal.orientation)),
                }
            }
            (None, None) => None,
        };
        let listener = Self {
            orders: seen.orders,
            goal: seen.goal,
            mission,
            drive: seen.drive,
        };
        (listener, now)
    }

    /// What the robot was told since it was last seen, if anything.
    pub fn hear(&mut self, seen: &Seen) -> Option<Told> {
        if seen.drive.is_some() {
            // Driven: only another speed is news.
            let changed = seen.drive != self.drive;
            self.orders = seen.orders;
            self.goal = seen.goal;
            self.drive = seen.drive;
            return changed.then_some(Told::Drive(seen.drive));
        }
        if seen.orders == self.orders {
            // Let go, without being told anything else.
            return self.drive.take().map(|_| Told::Drive(None));
        }
        self.orders = seen.orders;
        self.drive = None;
        let was = std::mem::replace(&mut self.goal, seen.goal);
        let mission: Vec<Order> = seen.mission.iter().map(Order::of).collect();
        if mission != self.mission && !mission.is_empty() {
            let old = std::mem::replace(&mut self.mission, mission);
            let new = &self.mission;
            let added = !old.is_empty() && new.len() > old.len() && new.starts_with(&old);
            return Some(match added {
                true => Told::Then(new[old.len()..].to_vec()),
                false => Told::Steps(new.clone()),
            });
        }
        self.mission = mission;
        match seen.goal {
            Some(goal) if was != Some(goal) => Some(Told::Go(goal.position, goal.orientation)),
            // Stopped while it went somewhere.
            None if was.is_some() => Some(Told::Stop),
            _ => None,
        }
    }
}

/// A goal that a program, the AI or a chat app sent the robot, real or
/// simulated, as it says it: how many it sent until then, x, y and z, and
/// the rotation as x, y, z and w, all zero for any heading.
pub type Sent = (u32, [f64; 3], [f64; 4]);

/// Finds out which goals a program, the AI or a chat app sent the robot
/// itself, which the session does not see: each one once, by its count.
#[derive(Default)]
pub struct Senders {
    /// The count of each, when last seen: the program's, then the chat
    /// app's. None when it sent none, or was not there, so that a program
    /// that starts again is heard from its first goal.
    counts: [Option<u32>; 2],
}

impl Senders {
    /// The goal that was sent since they were last seen, if one was, from
    /// what the program and the chat app say now. With two at once, the
    /// program's.
    pub fn hear(&mut self, now: [Option<Sent>; 2]) -> Option<Told> {
        let mut heard = None;
        for (count, sent) in self.counts.iter_mut().zip(now) {
            let new = sent.map(|(n, _, _)| n);
            if std::mem::replace(count, new) != new
                && let Some((_, position, rotation)) = sent
            {
                heard = heard.or(Some(Told::Go(position, rotation)));
            }
        }
        heard
    }
}

/// How fast the robot was driven by hand at `t`, from what it was told: none
/// while it was not.
pub fn driven_at(told: &[(f64, Told)], t: f64) -> Option<[f64; 4]> {
    let before = told.partition_point(|(when, _)| *when <= t);
    match &told[..before].last()?.1 {
        Told::Drive(speed) => *speed,
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn seen(orders: u32, goal: Option<[f64; 3]>, mission: &[Goal]) -> Seen<'_> {
        Seen {
            orders,
            goal: goal.map(Pose::at),
            mission,
            drive: None,
        }
    }

    #[test]
    fn steps_go_back_and_forth() {
        let goals = [
            Goal::At([1.0, 2.0, 0.0]),
            Goal::Hand(Hand::Close),
            Goal::Tool {
                tool: ToolName::new("suction").unwrap(),
            },
            Goal::Say {
                say: Words::new("hello").unwrap(),
            },
            Goal::Posture(Posture::Sit),
            Goal::Facing {
                at: [1.0, 0.0, 0.0],
                heading: 90.0,
            },
        ];
        for goal in &goals {
            let order = Order::of(goal);
            let back = order.goal().expect("a goal");
            assert_eq!(Order::of(&back), order);
        }
        let steps = Told::Steps(vec![Order::Grip(true)]);
        let text = serde_json::to_string(&steps).unwrap();
        let told: Told = serde_json::from_str(&text).unwrap();
        assert_eq!(told, steps);
    }

    #[test]
    fn what_the_robot_was_told_is_heard() {
        let none: [Goal; 0] = [];
        let (mut ear, now) = Listener::new(&seen(0, None, &none));
        assert_eq!(now, None);
        // Nothing new.
        assert_eq!(ear.hear(&seen(0, None, &none)), None);
        // A step of the panel.
        let one = [Goal::At([1.0, 0.0, 0.0])];
        let heard = ear.hear(&seen(1, Some([1.0, 0.0, 0.0]), &one));
        assert_eq!(heard, Some(Told::Steps(vec![Order::At([1.0, 0.0, 0.0])])));
        // One more after it.
        let two = [one[0], Goal::Hand(Hand::Open)];
        let heard = ear.hear(&seen(2, Some([1.0, 0.0, 0.0]), &two));
        assert_eq!(heard, Some(Told::Then(vec![Order::Grip(false)])));
        // A route's goal, which leaves the steps as they are.
        let heard = ear.hear(&seen(3, Some([3.0, 0.0, 0.0]), &two));
        assert_eq!(heard, Some(Told::Go([3.0, 0.0, 0.0], [0.0; 4])));
        // Stopped.
        assert_eq!(ear.hear(&seen(4, None, &two)), Some(Told::Stop));
        // Driven by hand: each new speed, then let go.
        let mut by_hand = seen(5, None, &two);
        by_hand.drive = Some([0.5, 0.0, 0.0, 0.0]);
        assert_eq!(ear.hear(&by_hand), Some(Told::Drive(by_hand.drive)));
        by_hand.orders = 6;
        assert_eq!(ear.hear(&by_hand), None);
        assert_eq!(ear.hear(&seen(6, None, &two)), Some(Told::Drive(None)));
        assert_eq!(ear.hear(&seen(6, None, &two)), None);
    }

    #[test]
    fn a_run_that_starts_on_a_goal_keeps_it() {
        let steps = [Goal::At([1.0, 0.0, 0.0]), Goal::At([2.0, 0.0, 0.0])];
        let (_, now) = Listener::new(&seen(1, Some([1.0, 0.0, 0.0]), &steps));
        let orders = steps.iter().map(Order::of).collect();
        assert_eq!(now, Some(Told::Steps(orders)));
        let (_, now) = Listener::new(&seen(1, Some([5.0, 0.0, 0.0]), &steps));
        assert_eq!(now, Some(Told::Go([5.0, 0.0, 0.0], [0.0; 4])));
    }

    #[test]
    fn goals_that_programs_send_are_heard_once() {
        let mut ear = Senders::default();
        let goal = |n: u32, x: f64| Some((n, [x, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]));
        let go = |x: f64| Some(Told::Go([x, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]));
        assert_eq!(ear.hear([None, None]), None);
        assert_eq!(ear.hear([goal(1, 1.0), None]), go(1.0));
        // The same goal again, as long as the count stays.
        assert_eq!(ear.hear([goal(1, 1.0), None]), None);
        // A second goal, even to the same place.
        assert_eq!(ear.hear([goal(2, 1.0), None]), go(1.0));
        // The program ended, and another one sent its first goal.
        assert_eq!(ear.hear([None, None]), None);
        assert_eq!(ear.hear([goal(1, 2.0), None]), go(2.0));
        // A count that went back is another program too.
        assert_eq!(ear.hear([goal(3, 4.0), None]), go(4.0));
        assert_eq!(ear.hear([goal(1, 5.0), None]), go(5.0));
        // The chat app's goals, apart from the program's.
        assert_eq!(ear.hear([goal(1, 5.0), goal(1, 6.0)]), go(6.0));
        assert_eq!(ear.hear([goal(1, 5.0), goal(1, 6.0)]), None);
        // Both at once: the program's first, as for driving.
        assert_eq!(ear.hear([goal(2, 7.0), goal(2, 8.0)]), go(7.0));
    }

    #[test]
    fn driving_by_hand_is_found_at_any_moment() {
        let told = [
            (1.0, Told::Drive(Some([0.5, 0.0, 0.0, 0.0]))),
            (2.0, Told::Drive(None)),
            (3.0, Told::Drive(Some([0.2, 0.0, 0.0, 1.0]))),
            (4.0, Told::Stop),
        ];
        assert_eq!(driven_at(&told, 0.5), None);
        assert_eq!(driven_at(&told, 1.5), Some([0.5, 0.0, 0.0, 0.0]));
        assert_eq!(driven_at(&told, 2.5), None);
        assert_eq!(driven_at(&told, 3.0), Some([0.2, 0.0, 0.0, 1.0]));
        assert_eq!(driven_at(&told, 9.0), None);
    }
}
