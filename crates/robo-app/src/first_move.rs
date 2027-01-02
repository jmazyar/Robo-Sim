//! The question before something else first moves a real robot: a program,
//! the AI, an AI chat app or a route. The app asks once, in a small window,
//! which robot, what wants to move it, what it is to do and how fast it may
//! go, and the command waits for the answer. Driving by hand, with the drive
//! pad or Click to send, is the user's own doing and is never asked about,
//! and neither is a simulated or a virtual robot.

use crate::session::Session;
use crate::theme::orange;
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::RichText;
use robo_msgs::limits::Limits;
use serde_json::{Value, json};

/// How many frames the question stays once its source no longer waits for
/// it, as when the program stopped: then it goes.
const GONE: u8 = 3;
/// How many answers are kept until their sources take them.
const MOST_ANSWERS: usize = 8;
/// How many stops of a route the question names.
const MOST_STOPS: usize = 4;
const WAITS: &str = "Nothing moves until you answer. Allow lasts until the robot disconnects, \
                     or this stops.";
const ALLOW: &str = "It may move this robot from now on, at the speed above. STOP still stops \
                     it.";
const DONT_ALLOW: &str = "It gets an error, and the robot stays still. Esc does the same.";
/// What a robot without driving limits, an arm, keeps to.
const ARM_SPEED: &str = "The limits in its robot file, slowed as chosen when it was let drive";

/// What a source was told about moving one real robot.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Leave {
    /// Not asked yet.
    #[default]
    Unasked,
    /// The question with this number shows, or was answered just now.
    Asking(u64),
    Allowed,
    Refused,
}

/// Whether a command that moves a real robot may go to it now.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Gate {
    Go,
    /// It waits for the user's answer: nothing moves meanwhile.
    Wait,
    /// The user chose Don't allow.
    No,
}

/// What the window asks.
#[derive(Clone, Debug, PartialEq)]
pub struct Question {
    /// Which robot, as the app names it.
    robot: String,
    /// What wants to move it: "The program patrol.py".
    who: String,
    /// What it is to do: "Go to x 1.0, y 2.0".
    what: String,
    /// The speed limits that it keeps to.
    speed: String,
}

impl Question {
    /// The question for `who`, which is to move the `i`th robot to do
    /// `what`.
    fn new(session: &Session, i: usize, who: &str, what: String) -> Self {
        let limits = session.body_of(i).and_then(|body| body.limits);
        Self {
            robot: robot_name(session, i),
            who: who.to_owned(),
            what,
            speed: speed_text(limits),
        }
    }
}

/// The question that shows, and the answers that wait for their sources.
#[derive(Resource, Default)]
pub struct FirstMove {
    /// Counts the questions, to tell their answers apart.
    count: u64,
    /// The question that shows, with its number.
    shown: Option<(u64, Question)>,
    /// The answers, true to allow, by their questions' numbers, until their
    /// sources take them.
    answers: Vec<(u64, bool)>,
    /// Frames since the source of the question that shows last waited for
    /// it: past [`GONE`], it left, and the question goes.
    unseen: u8,
}

impl FirstMove {
    /// Whether a source whose `leave` is this may move its real robot now.
    /// The first time, it asks `question`, once no other question shows, and
    /// waits for the answer. A source that waits calls this in every frame.
    fn gate(&mut self, leave: &mut Leave, question: impl FnOnce() -> Question) -> Gate {
        match *leave {
            Leave::Allowed => Gate::Go,
            Leave::Refused => Gate::No,
            Leave::Asking(n) => {
                if let Some(k) = self.answers.iter().position(|(m, _)| *m == n) {
                    let (_, yes) = self.answers.remove(k);
                    *leave = if yes { Leave::Allowed } else { Leave::Refused };
                    return if yes { Gate::Go } else { Gate::No };
                }
                match &self.shown {
                    Some((m, _)) if *m == n => self.unseen = 0,
                    // It went unanswered: it is asked again.
                    _ => *leave = Leave::Unasked,
                }
                Gate::Wait
            }
            Leave::Unasked => {
                if self.shown.is_none() {
                    self.count += 1;
                    self.shown = Some((self.count, question()));
                    self.unseen = 0;
                    *leave = Leave::Asking(self.count);
                }
                Gate::Wait
            }
        }
    }

    /// Answers the question that shows: true allows.
    fn answer(&mut self, yes: bool) {
        let Some((n, _)) = self.shown.take() else {
            return;
        };
        if self.answers.len() >= MOST_ANSWERS {
            self.answers.remove(0);
        }
        self.answers.push((n, yes));
    }

    /// Once a frame, after the sources: a question whose source no longer
    /// waits for it goes. Returns whether one shows.
    fn tick(&mut self) -> bool {
        if self.shown.is_none() {
            return false;
        }
        self.unseen = self.unseen.saturating_add(1);
        if self.unseen > GONE {
            self.shown = None;
        }
        self.shown.is_some()
    }
}

/// Whether moving the `i`th robot needs the user's leave first: a real
/// robot, not a virtual one, that may drive. A robot that only listens
/// moves for nobody, and says so itself.
pub fn asks(session: &Session, i: usize) -> bool {
    let driving = session.real_robot_of(i).is_some_and(|r| r.driving);
    driving && !session.is_practice_of(i)
}

/// Whether `who` may move the `i`th robot now, to do `what`, with `leaves`
/// telling what it was told of each robot, by number: asked once, the first
/// time, for a real robot. Call it in every frame while it waits.
pub fn ask_once(
    first: &mut FirstMove,
    leaves: &mut Vec<Leave>,
    session: &Session,
    i: usize,
    who: &str,
    what: impl FnOnce() -> String,
) -> Gate {
    if !asks(session, i) {
        return Gate::Go;
    }
    if leaves.len() <= i {
        leaves.resize(i + 1, Leave::Unasked);
    }
    first.gate(&mut leaves[i], || Question::new(session, i, who, what()))
}

/// The answer to a program or a chat app whose command the user did not
/// allow to move the `i`th robot.
pub fn refused(session: &Session, i: usize) -> String {
    let robot = robot_name(session, i);
    let error = format!(
        "The user chose Don't allow when the app asked whether this may move the real robot \
         {robot}, so it stays still. The app asks again once the program runs again, or the \
         chat connects again."
    );
    json!({"ok": false, "error": error}).to_string()
}

/// The `i`th robot as the question names it: its model, and its name too
/// when there are several.
fn robot_name(session: &Session, i: usize) -> String {
    let model = &session.cfg_of(i).name;
    match session.names.get(i) {
        Some(name) if session.names.len() > 1 => format!("{name} ({model})"),
        _ => model.clone(),
    }
}

/// The speed limits that a robot keeps to, in words.
fn speed_text(limits: Option<Limits>) -> String {
    let Some(limits) = limits else {
        return ARM_SPEED.to_owned();
    };
    let (ahead, turn) = (limits.ahead, limits.turn);
    let mut text = format!("At most {ahead:.2} m/s, turning at most {turn:.2} rad/s");
    if limits.climb > 0.0 {
        text.push_str(&format!(", climbing at most {:.2} m/s", limits.climb));
    }
    text
}

/// What a program's `line` asks the robot to do, in words, for the moves
/// that `robo_models::serve::gives_work` counts.
pub fn motion(line: &str) -> String {
    let value: Value = serde_json::from_str(line).unwrap_or_default();
    let number = |v: Option<&Value>| v.and_then(Value::as_f64).unwrap_or(0.0);
    let close = value.get("close").and_then(Value::as_bool) == Some(true);
    match field(&value, "do") {
        "go" => {
            let to = value.get("to");
            let at = |i: usize| number(to.and_then(|t| t.get(i)));
            format!("Go to x {:.1}, y {:.1}, z {:.1}", at(0), at(1), at(2))
        }
        "drive" => {
            let ahead = number(value.get("linear").and_then(|l| l.get(0)));
            let turn = number(value.get("turn"));
            format!("Drive at {ahead:.2} m/s, turning at {turn:.2} rad/s")
        }
        "grip" if close => "Close its gripper".to_owned(),
        "grip" => "Open its gripper".to_owned(),
        "tool_on" => "Switch its tool on".to_owned(),
        "tool_off" => "Switch its tool off".to_owned(),
        "use_tool" => format!("Pick up the tool '{}'", field(&value, "name")),
        "sit" => "Sit down".to_owned(),
        "stand" => "Stand up".to_owned(),
        "pose" => format!("Move its arm to the pose '{}'", field(&value, "name")),
        "other_arm" => format!("Move its arm '{}'", field(&value, "arm")),
        "body" => format!("Take the body pose '{}'", field(&value, "name")),
        "light" => "Change its lights".to_owned(),
        "pan_tilt" | "look_at" => "Turn its head".to_owned(),
        _ => "Move".to_owned(),
    }
}

/// The text of `key` in `value`: empty if it has none.
fn field<'a>(value: &'a Value, key: &str) -> &'a str {
    value.get(key).and_then(Value::as_str).unwrap_or_default()
}

/// What a route that goes to the stops called `names` does, in words, for
/// `rounds` rounds, or until it is stopped with None.
pub fn route_text(names: &[String], rounds: Option<u32>) -> String {
    let shown: Vec<&str> = names.iter().take(MOST_STOPS).map(String::as_str).collect();
    let mut text = format!("Follow the route: {}", shown.join(", "));
    if names.len() > MOST_STOPS {
        text.push_str(&format!(" and {} more", names.len() - MOST_STOPS));
    }
    match rounds {
        Some(1) => {}
        Some(n) => text.push_str(&format!(", {n} rounds")),
        None => text.push_str(", round after round until it is stopped"),
    }
    text
}

/// Shows the question, if one waits, and takes the answer. Costs nothing
/// while none does.
pub fn window(mut contexts: EguiContexts, mut first: ResMut<FirstMove>) -> Result {
    // Read first, so that it counts as changed only while a question shows.
    if first.shown.is_none() {
        return Ok(());
    }
    let first = &mut *first;
    if !first.tick() {
        return Ok(());
    }
    let Some((_, question)) = &first.shown else {
        return Ok(());
    };
    let ctx = contexts.ctx_mut()?;
    if let Some(yes) = ask(ctx, question) {
        first.answer(yes);
    }
    Ok(())
}

/// Asks `question`. Returns the answer, once given: Esc does not allow.
fn ask(ctx: &egui::Context, question: &Question) -> Option<bool> {
    let mut answer = None;
    egui::Window::new("Move the real robot?")
        .id(egui::Id::new("first move"))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.set_max_width(360.0);
            let title = format!("{} wants to move a real robot.", question.who);
            ui.label(RichText::new(title).strong());
            let grid = egui::Grid::new("first move").num_columns(2);
            grid.show(ui, |ui| {
                let rows = [
                    ("Robot", &question.robot),
                    ("To do", &question.what),
                    ("Speed", &question.speed),
                ];
                for (name, text) in rows {
                    ui.label(name);
                    ui.label(text.as_str());
                    ui.end_row();
                }
            });
            ui.colored_label(orange(), WAITS);
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                if ui.button("Allow").on_hover_text(ALLOW).clicked() {
                    answer = Some(true);
                }
                let dont = ui.button("Don't allow");
                if dont.on_hover_text(DONT_ALLOW).clicked() {
                    answer = Some(false);
                }
            });
        });
    // Not while typing: there Esc only leaves the text box.
    let esc = ctx.input(|i| i.key_pressed(egui::Key::Escape));
    let focused = ctx.memory(|m| m.focused());
    let typing = focused.is_some_and(|id| egui::TextEdit::load_state(ctx, id).is_some());
    if esc && !typing {
        answer = Some(false);
    }
    answer
}

#[cfg(test)]
mod tests {
    use super::*;

    fn question(what: &str) -> Question {
        Question {
            robot: "amr".into(),
            who: "The program patrol.py".into(),
            what: what.into(),
            speed: speed_text(None),
        }
    }

    #[test]
    fn the_first_move_waits_for_the_answer() {
        let mut first = FirstMove::default();
        let mut leave = Leave::Unasked;
        assert_eq!(first.gate(&mut leave, || question("Go")), Gate::Wait);
        assert_eq!(leave, Leave::Asking(1));
        // It waits as long as the question shows.
        assert!(first.tick());
        assert_eq!(first.gate(&mut leave, || question("Go")), Gate::Wait);
        first.answer(true);
        assert!(!first.tick());
        assert_eq!(first.gate(&mut leave, || question("Go")), Gate::Go);
        // Asked once: the next moves go at once.
        assert_eq!(leave, Leave::Allowed);
        assert_eq!(first.gate(&mut leave, || question("Go")), Gate::Go);
        assert!(first.shown.is_none());
    }

    #[test]
    fn dont_allow_refuses_each_move() {
        let mut first = FirstMove::default();
        let mut leave = Leave::Unasked;
        first.gate(&mut leave, || question("Drive"));
        first.answer(false);
        assert_eq!(first.gate(&mut leave, || question("Drive")), Gate::No);
        assert_eq!(first.gate(&mut leave, || question("Drive")), Gate::No);
        assert!(first.shown.is_none());
    }

    #[test]
    fn one_question_shows_at_a_time() {
        let mut first = FirstMove::default();
        let (mut program, mut chat) = (Leave::Unasked, Leave::Unasked);
        first.gate(&mut program, || question("Go"));
        // The chat waits, unasked, while the program's question shows.
        assert_eq!(first.gate(&mut chat, || question("Drive")), Gate::Wait);
        assert_eq!(chat, Leave::Unasked);
        first.answer(true);
        assert_eq!(first.gate(&mut chat, || question("Drive")), Gate::Wait);
        assert_eq!(chat, Leave::Asking(2));
        // The program's answer waited for it meanwhile.
        assert_eq!(first.gate(&mut program, || question("Go")), Gate::Go);
        let shown = first.shown.as_ref().map(|(_, q)| q.what.as_str());
        assert_eq!(shown, Some("Drive"));
    }

    #[test]
    fn a_question_whose_source_left_goes() {
        let mut first = FirstMove::default();
        let mut leave = Leave::Unasked;
        first.gate(&mut leave, || question("Go"));
        for _ in 0..GONE {
            assert!(first.tick());
        }
        assert!(!first.tick());
        // A source that comes back is asked again.
        assert_eq!(first.gate(&mut leave, || question("Go")), Gate::Wait);
        assert_eq!(leave, Leave::Unasked);
        first.gate(&mut leave, || question("Go"));
        assert_eq!(leave, Leave::Asking(2));
        // A late answer to nothing is no answer.
        first.answer(true);
        first.answer(false);
        assert_eq!(first.answers, [(2, true)]);
    }

    #[test]
    fn the_question_says_what_it_is_to_do() {
        let go = r#"{"do": "go", "to": [1, 2.5, 0], "robot": "amr"}"#;
        assert_eq!(motion(go), "Go to x 1.0, y 2.5, z 0.0");
        let drive = r#"{"do": "drive", "linear": [0.2, 0, 0], "turn": -0.5}"#;
        let said = motion(drive);
        assert_eq!(said, "Drive at 0.20 m/s, turning at -0.50 rad/s");
        let close = r#"{"do": "grip", "close": true}"#;
        assert_eq!(motion(close), "Close its gripper");
        let open = r#"{"do": "grip", "close": false}"#;
        assert_eq!(motion(open), "Open its gripper");
        let pose = r#"{"do": "pose", "name": "home"}"#;
        assert_eq!(motion(pose), "Move its arm to the pose 'home'");
        let look = r#"{"do": "look_at", "at": [1, 0, 0]}"#;
        assert_eq!(motion(look), "Turn its head");
        assert_eq!(motion("not json"), "Move");
    }

    #[test]
    fn the_question_says_how_fast() {
        let limits = Limits {
            ahead: 0.25,
            turn: 0.5,
            aside: 0.0,
            climb: 0.0,
        };
        let text = speed_text(Some(limits));
        assert_eq!(text, "At most 0.25 m/s, turning at most 0.50 rad/s");
        let drone = Limits {
            climb: 0.3,
            ..limits
        };
        let text = speed_text(Some(drone));
        assert!(text.ends_with(", climbing at most 0.30 m/s"), "{text}");
        assert_eq!(speed_text(None), ARM_SPEED);
    }

    #[test]
    fn a_route_is_told_by_its_stops() {
        let names: Vec<String> = (1..=6).map(|n| format!("Spot {n}")).collect();
        let once = route_text(&names[..2], Some(1));
        assert_eq!(once, "Follow the route: Spot 1, Spot 2");
        let many = route_text(&names, Some(3));
        assert_eq!(
            many,
            "Follow the route: Spot 1, Spot 2, Spot 3, Spot 4 and 2 more, 3 rounds"
        );
        let forever = route_text(&names[..1], None);
        assert!(forever.ends_with("until it is stopped"), "{forever}");
    }
}
