//! How a running program, or an AI chat app, talks to the app: lines of JSON
//! over a local connection, answered with the simulation in the view.

use super::Programs;
use super::python::install;
use crate::Options;
use crate::ai::RealLeave;
use crate::files::locked;
use crate::first_move::{self, FirstMove, Gate, Leave};
use crate::runs;
use crate::session::Session;
use anyhow::bail;
use bevy::prelude::*;
use robo_models::serve::{Answer, ExportAsked, Guest, export_asked};
use robo_msgs::Twist;
use serde_json::{Value, json};
use std::collections::{BTreeMap, VecDeque};
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{Shutdown, TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant, SystemTime};

/// Where AI chat apps reach the app, through `python/robosim_mcp.py`.
pub const CHAT_PORT: u16 = 47447;
/// The file in the data folder that holds the chat port's token while chat
/// apps are welcome: `python/robosim_mcp.py` reads it, and shows the token
/// first, as a program does.
pub const CHAT_TOKEN: &str = "chat-token";
/// The answer to a second chat app, while one is connected.
const CHAT_BUSY: &str = "{\"ok\": false, \"error\": \"Another AI chat uses Robo-Sim now. \
                         Disconnect it in AI settings.\"}";
/// How the app begins to say why a step of the simulated robot failed.
const STOPPED: &str = "The mission stopped: ";
/// The answer to a chat app while real robots are connected, and chat apps
/// may not drive them.
const NOT_LET: &str = "{\"ok\": false, \"error\": \"Real robots are connected, and chat apps may \
                       not use them: turn on Let chat apps drive the real robots in the app's \
                       AI settings first.\"}";
const REAL_CHANGED: &str = "The robots changed, so the chat was disconnected. It connects again \
                            when it next uses a tool.";
const TAKEN_BACK: &str = "Chat apps may no longer drive the real robots: the chat was \
                          disconnected, and the robots stopped.";
const STOPPED_BY_HAND: &str = "A robot that the chat moved was stopped or taken over, so chat \
                               apps may no longer drive the real robots. Turn the switch on \
                               again to let them.";
/// How long a chat app that moved real robots may ask nothing, and wait for
/// no step, before they stop.
const QUIET: Duration = Duration::from_millis(1500);
/// The answer to a request for a robot that the simulation does not have.
const NOT_HERE: &str = "{\"ok\": false, \"error\": \"That robot is not in this simulation.\"}";
/// The longest line that the app reads, in bytes: a longer one ends the
/// connection.
const MAX_LINE: u64 = 1_000_000;
/// The most lines that may wait for their answers, and their most bytes:
/// more end the connection.
const MOST_WAITING: usize = 1_000;
const MOST_WAITING_BYTES: usize = 16_000_000;
/// How long a program has to show its token once it connected.
const TOKEN_WAIT: Duration = Duration::from_secs(10);
/// Asks for the state of the robot that a request without a name is for.
const STATE: &str = "{\"do\": \"state\"}";
/// What the question before the first move calls a chat app.
const CHAT_WHO: &str = "The AI chat app";

/// Where a dataset that a program asked for was written, or why not.
type Exported = Result<PathBuf, String>;

/// The running program's connection to the app.
pub(super) struct Link {
    listener: TcpListener,
    stream: Option<TcpStream>,
    /// Lines from the program, not answered yet.
    lines: Arc<Mutex<VecDeque<String>>>,
    guest: Guest,
    /// The simulated time at which to answer the program's step.
    until: Option<f64>,
    /// The program closed its connection.
    closed: Arc<AtomicBool>,
    /// The secret that the program sends first, as `{"token": "..."}`, so
    /// that only the program that the app started, or a chat app that read
    /// [`CHAT_TOKEN`], drives the robot. Anything else, such as a web page
    /// that sends an HTTP request, is turned away on its first line.
    token: String,
    /// The connection that showed the token first, until it is taken.
    shown: Arc<Mutex<Option<TcpStream>>>,
    /// Whether a connection showed the token: later ones are turned away.
    chosen: Arc<AtomicBool>,
    /// The simulation that it drives, as [`Session::generation`] counts: a
    /// higher one is another simulation.
    pub(super) generation: u32,
    /// It drives real robots, not a simulation.
    pub(super) real: bool,
    /// The failed steps of each robot that the program was told of, by its
    /// number, as [`Session::failures_of`] counts.
    failures: Vec<u32>,
    /// What each real robot was given to do by the user, by its number, as
    /// [`Session::orders_of`] counts: when that changes, somebody stopped it
    /// or took it over, and the program's driving by hand ends.
    orders: Vec<u32>,
    /// The real robots that the program gave something to do, by their
    /// number, with their [`Session::orders_of`] then: when that changes,
    /// somebody stopped one or took it over, and the program ends.
    moved: Vec<Option<u32>>,
    /// How the program drives each simulated robot by hand, by its number,
    /// as long as that robot is driven so: see [`Link::driven`].
    driving: Vec<Option<Twist>>,
    /// The robot that a request without a robot's name is for: the one that
    /// was chosen when the link was made.
    lead: usize,
    /// The dataset that the program asked for with `export_run`, while it
    /// is being written on another thread: its answer waits until then.
    /// Behind a lock only so that the app's resources stay shareable.
    exporting: Option<Mutex<mpsc::Receiver<Exported>>>,
    /// What the question before its first move of a real robot calls it:
    /// "The program patrol.py".
    pub(super) who: String,
    /// What the user said to that question, for each real robot by its
    /// number. A new program, or a chat that connects again, is asked again.
    leave: Vec<Leave>,
}

impl Link {
    /// Listens on any free port, for a program that drives the simulation
    /// of `session`. The program shows [`Link::token`] first.
    pub(super) fn new(guest: Guest, session: &Session) -> std::io::Result<Self> {
        Self::at(guest, 0, session)
    }

    /// Listens on `port`, or on any free one for 0, with a new token.
    fn at(guest: Guest, port: u16, session: &Session) -> std::io::Result<Self> {
        let listener = TcpListener::bind(("127.0.0.1", port))?;
        listener.set_nonblocking(true)?;
        let token = new_token(listener.local_addr()?.port());
        let mut link = Self {
            listener,
            stream: None,
            lines: Arc::default(),
            guest,
            until: None,
            closed: Arc::default(),
            token,
            shown: Arc::default(),
            chosen: Arc::default(),
            generation: session.generation,
            real: session.is_real(),
            failures: Vec::new(),
            orders: Vec::new(),
            moved: Vec::new(),
            driving: Vec::new(),
            lead: session.chosen(),
            exporting: None,
            who: "A program".into(),
            leave: Vec::new(),
        };
        link.skip_failures(session);
        Ok(link)
    }

    /// Tells the program when a step of any robot failed since it last
    /// looked, and why: the app takes that from the runner to show it.
    fn hear_failures(&mut self, session: &Session) {
        // A robot that the program was not told of yet has none.
        self.failures.resize(session.names.len(), 0);
        for (i, told) in self.failures.iter_mut().enumerate() {
            let count = session.failures_of(i);
            if *told != count {
                *told = count;
                self.guest.step_failed(i, session.failure_of(i).to_owned());
            }
        }
    }

    /// Takes the failed steps so far as told: the program does not hear of
    /// them.
    fn skip_failures(&mut self, session: &Session) {
        let counts = (0..session.names.len()).map(|i| session.failures_of(i));
        self.failures.clear();
        self.failures.extend(counts);
    }

    /// How the program drives the `robot`th robot by hand now, real or
    /// simulated: the speed that it sends. None when it does not, such as
    /// once it went quiet, or somebody stopped the robot or took it over.
    pub(super) fn driven(&self, robot: usize) -> Option<Twist> {
        self.stream.as_ref()?;
        match self.real {
            true => self.guest.manual_of(robot),
            false => self.driving.get(robot).copied().flatten(),
        }
    }

    /// The last goal that the program sent the `robot`th robot, real or
    /// simulated, as long as it is connected: see [`Guest::goal_of`].
    pub(super) fn goal(&self, robot: usize) -> Option<(u32, [f64; 3], [f64; 4])> {
        self.stream.as_ref()?;
        self.guest.goal_of(robot)
    }

    /// Whether somebody stopped a real robot that the program moved, or gave
    /// it something else to do, since the program moved it.
    pub(super) fn stopped_by_hand(&self, session: &Session) -> bool {
        for (i, then) in self.moved.iter().enumerate() {
            if then.is_some_and(|o| o != session.orders_of(i)) {
                return true;
            }
        }
        false
    }

    /// Whether the program moved the `robot`th real robot.
    fn has_moved(&self, robot: usize) -> bool {
        self.moved.get(robot).is_some_and(Option::is_some)
    }

    /// Once the program closed its connection: it drives nothing any more,
    /// so the real robots that it moved stop, and a step that it waited for
    /// is not answered. True when such robots stopped just now.
    pub(super) fn left(&mut self, session: &Session) -> bool {
        if self.stream.is_none() || !self.closed.load(Ordering::Relaxed) {
            return false;
        }
        self.stream = None;
        locked(&self.lines).clear();
        // It waits for no step any more, so it is not taken as attentive.
        if self.until.take().is_some() && self.real {
            let _ = self.guest.reply_real(None);
        }
        for i in 0..session.names.len() {
            self.guest.forget_manual(i);
        }
        self.driving.fill(None);
        let mut stopped = false;
        for (i, then) in self.moved.iter_mut().enumerate() {
            if then.take().is_some()
                && let Some(body) = session.body_of(i)
            {
                body.driver.stop();
                stopped = true;
            }
        }
        stopped
    }

    /// Forgets how the program drove a simulated robot by hand once that
    /// robot is driven otherwise, such as when somebody stopped it.
    fn check_driving(&mut self, session: &mut Session) {
        self.driving.resize(session.names.len(), None);
        if self.driving.iter().all(Option::is_none) {
            return;
        }
        let Some((runner, _)) = session.for_program() else {
            self.driving.fill(None);
            return;
        };
        let robots = runner.sim.robots();
        for (i, twist) in self.driving.iter_mut().enumerate() {
            let now = if i < robots {
                runner.pilot(i).manual
            } else {
                None
            };
            if *twist != now {
                *twist = None;
            }
        }
    }

    pub(super) fn port(&self) -> std::io::Result<u16> {
        Ok(self.listener.local_addr()?.port())
    }

    /// The secret that the program sends first.
    pub(super) fn token(&self) -> &str {
        &self.token
    }

    /// Takes the program's connection, once it comes. Each connection shows
    /// the token on a thread of its own, and the first that does is the
    /// program's: one that does not is closed, and the app goes on
    /// listening.
    fn accept(&mut self) {
        while let Ok((stream, _)) = self.listener.accept() {
            let welcome = Welcome {
                token: self.token.clone(),
                lines: Arc::clone(&self.lines),
                closed: Arc::clone(&self.closed),
                shown: Arc::clone(&self.shown),
                chosen: Arc::clone(&self.chosen),
            };
            std::thread::spawn(move || welcome.check(stream));
        }
        if let Some(stream) = locked(&self.shown).take() {
            self.stream = Some(stream);
        }
    }

    /// Draws what the program plotted in the Graphs window.
    pub(super) fn plot(&mut self, session: &mut Session) {
        let time = if session.is_real() {
            let Some(body) = session.body_of(self.lead) else {
                return;
            };
            body.time
        } else {
            let Some((runner, _)) = session.for_program() else {
                return;
            };
            runner.sim.time()
        };
        if let Some(values) = self.guest.take_plots() {
            session.from_program.add_more(time, values);
        }
    }

    /// Answers what the program asked, as far as the simulation has come.
    /// While `held`, its requests wait for their answers. The first move of
    /// each real robot waits for the user's answer to `first`'s question.
    pub(super) fn serve(&mut self, session: &mut Session, held: bool, first: &mut FirstMove) {
        self.hear_failures(session);
        self.check_driving(session);
        if self.stream.is_none() {
            self.accept();
        }
        if held || self.stream.is_none() {
            return;
        }
        if session.is_real() {
            self.serve_real(session, first);
            return;
        }
        let lead = self.lead;
        let state = |guest: &mut Guest| match session.for_program_of(lead) {
            Some((runner, seen)) => guest.answer(runner, seen, STATE),
            None => Answer::Now(NOT_HERE.to_owned()),
        };
        if !self.answer_export(state) {
            return;
        }
        let Some(stream) = &mut self.stream else {
            return;
        };
        if let Some(until) = self.until {
            let Some((runner, seen)) = session.for_program_of(self.guest.asked()) else {
                self.until = None;
                let _ = writeln!(stream, "{NOT_HERE}");
                return;
            };
            if runner.sim.time() < until {
                return;
            }
            self.until = None;
            let _ = writeln!(stream, "{}", self.guest.reply(runner, seen));
        }
        loop {
            let Some(line) = locked(&self.lines).pop_front() else {
                return;
            };
            // Only the app keeps the runs: their datasets are written here.
            if line.contains("export_run")
                && let Some(asked) = export_asked(&line)
            {
                self.exporting = Some(Mutex::new(begin_export(asked, &self.guest, session)));
                return;
            }
            // For the robot that it names, which has sensors of its own.
            let robot = match self.guest.robot_for(&line) {
                Ok(robot) => robot,
                Err(reply) => {
                    let _ = writeln!(stream, "{reply}");
                    continue;
                }
            };
            let Some((runner, seen)) = session.for_program_of(robot) else {
                let _ = writeln!(stream, "{NOT_HERE}");
                continue;
            };
            let before = runner.pilot(robot).manual;
            let answer = self.guest.answer(runner, seen, &line);
            let after = runner.pilot(robot).manual;
            // How the program drives it by hand, once that changed.
            if after != before
                && let Some(twist) = self.driving.get_mut(robot)
            {
                *twist = after;
            }
            match answer {
                Answer::Now(reply) => {
                    let _ = writeln!(stream, "{reply}");
                }
                Answer::After(seconds) => {
                    self.until = Some(runner.sim.time() + seconds);
                    return;
                }
            }
        }
    }
}

impl Link {
    /// The same for real robots: each line goes to the robot that it names,
    /// as long as that one is heard, and a step waits as long in real time.
    /// A line that first moves a real robot waits, with the lines after it,
    /// until the user allows it: see [`first_move`].
    fn serve_real(&mut self, session: &Session, first: &mut FirstMove) {
        self.drive_by_hand(session);
        let lead = self.lead;
        let state = |guest: &mut Guest| guest.answer_real(session.body_of(lead).as_ref(), STATE);
        if !self.answer_export(state) {
            return;
        }
        let Some(stream) = &mut self.stream else {
            return;
        };
        if let Some(until) = self.until {
            let body = session.body_of(self.guest.asked());
            if body.as_ref().is_some_and(|b| b.time < until) {
                return;
            }
            self.until = None;
            let _ = writeln!(stream, "{}", self.guest.reply_real(body.as_ref()));
        }
        loop {
            let Some(line) = locked(&self.lines).pop_front() else {
                return;
            };
            if line.contains("export_run")
                && let Some(asked) = export_asked(&line)
            {
                self.exporting = Some(Mutex::new(begin_export(asked, &self.guest, session)));
                return;
            }
            let robot = match self.guest.robot_for(&line) {
                Ok(robot) => robot,
                Err(reply) => {
                    let _ = writeln!(stream, "{reply}");
                    continue;
                }
            };
            if moves(&line) {
                let what = || first_move::motion(&line);
                let leave = &mut self.leave;
                match first_move::ask_once(first, leave, session, robot, &self.who, what) {
                    Gate::Go => {}
                    Gate::Wait => {
                        locked(&self.lines).push_front(line);
                        return;
                    }
                    Gate::No => {
                        let _ = writeln!(stream, "{}", first_move::refused(session, robot));
                        continue;
                    }
                }
            }
            // Which robots it moves, with what each was given to do then.
            if let Some(then) = self.moved.get_mut(robot)
                && then.is_none()
                && moves(&line)
            {
                *then = Some(session.orders_of(robot));
            }
            let body = session.body_of(robot);
            match self.guest.answer_real(body.as_ref(), &line) {
                Answer::Now(reply) => {
                    let _ = writeln!(stream, "{reply}");
                }
                Answer::After(seconds) => {
                    let now = body.as_ref().map_or(0.0, |b| b.time);
                    self.until = Some(now + seconds);
                    return;
                }
            }
        }
    }

    /// Answers the program's `export_run` once its dataset is written: the
    /// state of the robot that a request without a name is for, which
    /// `state` asks its guest for, and where the dataset is. False while it
    /// is being written: the program's next lines wait for it.
    fn answer_export(&mut self, state: impl FnOnce(&mut Guest) -> Answer) -> bool {
        let Some(exporting) = &mut self.exporting else {
            return true;
        };
        let tried = match exporting.get_mut() {
            Ok(receiver) => receiver.try_recv(),
            Err(_) => Err(mpsc::TryRecvError::Disconnected),
        };
        let done = match tried {
            Ok(done) => done,
            Err(mpsc::TryRecvError::Empty) => return false,
            Err(mpsc::TryRecvError::Disconnected) => Err("the dataset was not written".into()),
        };
        self.exporting = None;
        let answer = match state(&mut self.guest) {
            Answer::Now(state) => export_answer(&state, done),
            Answer::After(_) => export_answer("", done),
        };
        if let Some(stream) = &mut self.stream {
            let _ = writeln!(stream, "{answer}");
        }
        true
    }

    /// Drives each real robot by hand as the program asks, as long as it
    /// asks: a real robot goes on only while that is sent again and again.
    /// It ends when the robot is not heard, when somebody stops it or gives
    /// it something else to do, and when the program asks nothing for 2 s
    /// without a step to wait for, as when it hangs: the robot stops then.
    fn drive_by_hand(&mut self, session: &Session) {
        let robots = session.names.len();
        self.orders.resize(robots, 0);
        self.moved.resize(robots, None);
        for (i, told) in self.orders.iter_mut().enumerate() {
            let orders = session.orders_of(i);
            let body = session.body_of(i);
            let lost = body.as_ref().is_none_or(|b| b.lost);
            // Not the old twist again once it is heard again.
            if std::mem::replace(told, orders) != orders || lost {
                self.guest.forget_manual(i);
            }
            let Some(body) = body else {
                continue;
            };
            if self.guest.neglects(i) {
                self.guest.forget_manual(i);
                body.driver.stop();
            } else if let Some(twist) = self.guest.manual_of(i) {
                body.driver.manual(twist);
            }
        }
    }
}

/// Starts writing the dataset that a program asks for with `export_run`, of
/// a saved run of the simulation that `guest` answers for, on another
/// thread: its answer comes on the receiver.
fn begin_export(asked: ExportAsked, guest: &Guest, session: &Session) -> mpsc::Receiver<Exported> {
    let Some(data) = guest.data_folder() else {
        let (send, answer) = mpsc::channel();
        let _ = send.send(Err("the app has no data folder".into()));
        return answer;
    };
    let scene = Some(guest.scene().clone());
    runs::export_saved(asked, runs::Robots::of(session), scene, data)
}

/// The answer to `export_run`: `state`, the answer to a request for the
/// state, with the dataset's folder in it as `dataset`; or why it was not
/// written.
fn export_answer(state: &str, done: Exported) -> String {
    let folder = match done {
        Ok(folder) => folder,
        Err(e) => return json!({"ok": false, "error": e}).to_string(),
    };
    let Ok(mut answer) = serde_json::from_str::<Value>(state) else {
        let e = format!("the dataset is in {}", folder.display());
        return json!({"ok": false, "error": e}).to_string();
    };
    let fields = answer.get_mut("state").and_then(Value::as_object_mut);
    if let Some(fields) = fields {
        fields.insert("dataset".into(), json!(folder.to_string_lossy()));
    }
    answer.to_string()
}

/// What a connection needs to show the token, and then to be heard.
struct Welcome {
    token: String,
    lines: Arc<Mutex<VecDeque<String>>>,
    closed: Arc<AtomicBool>,
    shown: Arc<Mutex<Option<TcpStream>>>,
    chosen: Arc<AtomicBool>,
}

impl Welcome {
    /// Reads the first line of `stream`: if it shows the token, and no other
    /// connection did, the program's lines come from it. Otherwise it is
    /// closed.
    fn check(self, stream: TcpStream) {
        let blocks = stream.set_nonblocking(false).is_ok();
        if !blocks || stream.set_read_timeout(Some(TOKEN_WAIT)).is_err() {
            let _ = stream.shutdown(Shutdown::Both);
            return;
        }
        let mut reader = BufReader::new(stream);
        let first = next_line(&mut reader);
        let shows = first.is_some_and(|line| shows_token(&line, &self.token));
        let writer = reader.get_ref().try_clone();
        let writer = match writer {
            Ok(writer) if shows && reader.get_ref().set_read_timeout(None).is_ok() => writer,
            _ => {
                let _ = reader.get_ref().shutdown(Shutdown::Both);
                return;
            }
        };
        // Only the first that shows it.
        if self.chosen.swap(true, Ordering::Relaxed) {
            let _ = writer.shutdown(Shutdown::Both);
            return;
        }
        self.closed.store(false, Ordering::Relaxed);
        *locked(&self.shown) = Some(writer);
        listen(reader, &self.lines, &self.closed);
    }
}

/// A secret of 128 bits, as hex: from the operating system's random keys
/// of `RandomState`, mixed with the time, the process and the `port`.
fn new_token(port: u16) -> String {
    use std::collections::hash_map::RandomState;
    use std::hash::{BuildHasher, Hasher};
    let since = SystemTime::now().duration_since(SystemTime::UNIX_EPOCH);
    let nanos = since.map_or(0, |d| d.as_nanos());
    let half = |part: u8| {
        let mut hasher = RandomState::new().build_hasher();
        hasher.write_u8(part);
        hasher.write_u128(nanos);
        hasher.write_u32(std::process::id());
        hasher.write_u16(port);
        hasher.finish()
    };
    let token = (u128::from(half(0)) << 64) | u128::from(half(1));
    format!("{token:032x}")
}

/// Whether `line` is `{"token": ...}` with this `token`. Compares every
/// byte, so that how long it takes tells nothing of the token.
fn shows_token(line: &str, token: &str) -> bool {
    let Ok(value) = serde_json::from_str::<Value>(line) else {
        return false;
    };
    let given = value
        .get("token")
        .and_then(Value::as_str)
        .unwrap_or_default();
    let (given, token) = (given.as_bytes(), token.as_bytes());
    let differ = (given.iter().zip(token)).fold(0, |d, (a, b)| d | (a ^ b));
    given.len() == token.len() && differ == 0
}

/// Whether `line` only shows a token: a program sends one first, which
/// [`Welcome::check`] took, and may send it again.
fn only_token(line: &str) -> bool {
    if !line.contains("\"token\"") {
        return false;
    }
    let value = serde_json::from_str::<Value>(line);
    value.is_ok_and(|v| v.get("token").is_some() && v.get("do").is_none())
}

/// The next line from `reader`, without its line end. None at the end, on
/// an error, and for a line longer than [`MAX_LINE`].
fn next_line(reader: &mut impl BufRead) -> Option<String> {
    let mut line = String::new();
    match reader.by_ref().take(MAX_LINE).read_line(&mut line) {
        Ok(n) if n > 0 && line.ends_with('\n') => {}
        _ => return None,
    }
    line.pop();
    if line.ends_with('\r') {
        line.pop();
    }
    Some(line)
}

/// Keeps the lines from `reader` in `lines` until it closes, sends a line
/// that is too long, or sends more than may wait: its connection ends then.
fn listen(mut reader: BufReader<TcpStream>, lines: &Mutex<VecDeque<String>>, closed: &AtomicBool) {
    while let Some(line) = next_line(&mut reader) {
        if only_token(&line) {
            continue;
        }
        let mut waiting = locked(lines);
        let bytes: usize = waiting.iter().map(String::len).sum();
        if waiting.len() >= MOST_WAITING || bytes + line.len() > MOST_WAITING_BYTES {
            break;
        }
        waiting.push_back(line);
    }
    let _ = reader.get_ref().shutdown(Shutdown::Both);
    closed.store(true, Ordering::Relaxed);
}

/// What answers a program: the robots and the scene shown now. A request
/// that names no robot is for the chosen one; one that names a robot is for
/// that one. Its photos go in the `captures` folder of Robo-Sim's data
/// `folder`.
pub(super) fn new_guest(
    session: &Session,
    options: &Options,
    folder: &Path,
) -> anyhow::Result<Guest> {
    let mut guest = Guest::new(session.cfg_of(0).clone(), options.scene()?)?;
    for (i, name) in session.names.iter().enumerate().skip(1) {
        guest.add_robot(name, session.cfg_of(i).clone())?;
    }
    guest.lead_by(session.chosen());
    guest.save_photos_in(folder);
    Ok(guest)
}

/// What the app says when a step of the simulated robot failed, and why.
pub(crate) fn stopped(why: &str) -> String {
    format!("{STOPPED}{why}.")
}

/// Adds a pose that the app saved to the robot of the running program and
/// of the AI chat app, which keep a copy of their own, so that they can use
/// it at once.
/// The pose is of the `robot`th robot's arm.
pub(crate) fn add_pose(
    programs: &mut Programs,
    chats: &mut Chats,
    robot: usize,
    name: &str,
    q: &[f64],
) {
    let job = programs.job.as_mut().and_then(|job| job.link.as_mut());
    for link in job.into_iter().chain(chats.link.as_mut()) {
        link.guest.add_pose(robot, name, q);
    }
}

/// The same for a body pose of the `robot`th robot's 3D model.
pub(crate) fn add_body_pose(
    programs: &mut Programs,
    chats: &mut Chats,
    robot: usize,
    name: &str,
    angles: &BTreeMap<String, f64>,
) {
    let job = programs.job.as_mut().and_then(|job| job.link.as_mut());
    for link in job.into_iter().chain(chats.link.as_mut()) {
        link.guest.add_body_pose(robot, name, angles.clone());
    }
}

/// AI chat apps, such as Cursor, VS Code and Windsurf, that see and drive the
/// robot in the view, one at a time.
#[derive(Resource, Default)]
pub struct Chats {
    link: Option<Link>,
    /// Robo-Sim's data folder, where chat apps' photos go.
    folder: PathBuf,
    /// What went wrong, or what was done.
    pub said: String,
    /// The user's leave for chat apps to drive the real robots connected
    /// now. It is off each time real robots connect.
    pub leave: RealLeave,
    /// The real robots that the chat app gave something to do, by their
    /// number, with their [`Session::orders_of`] then: when that changes,
    /// somebody stopped one or took it over.
    moved: Vec<Option<u32>>,
    /// When the chat app last asked something of real robots, or waited for
    /// a step.
    heard: Option<Instant>,
}

impl Chats {
    /// Whether chat apps are welcome.
    pub fn listens(&self) -> bool {
        self.link.is_some()
    }

    /// Whether a chat app is connected now.
    pub fn connected(&self) -> bool {
        self.link.as_ref().is_some_and(|link| link.stream.is_some())
    }

    /// How the chat app drives the `robot`th robot by hand now, real or
    /// simulated, as [`Programs::driven_by_program`] says for a program.
    pub fn driven(&self, robot: usize) -> Option<Twist> {
        self.link.as_ref()?.driven(robot)
    }

    /// The last goal that the chat app sent the `robot`th robot, real or
    /// simulated, as [`Programs::goal_by_program`] says for a program.
    pub fn goal(&self, robot: usize) -> Option<(u32, [f64; 3], [f64; 4])> {
        self.link.as_ref()?.goal(robot)
    }

    /// Takes back the leave for chat apps to drive the real robots: the
    /// chat is disconnected, and the robots stop.
    pub fn take_back(&mut self, session: &mut Session) {
        self.end_real(session, TAKEN_BACK);
    }

    /// Ends what the chat app does with the real robots, and says `why`: it
    /// is disconnected, the robots stop, and it may not drive them until
    /// the switch is on again.
    fn end_real(&mut self, session: &mut Session, why: &str) {
        self.leave.take_back();
        self.moved.clear();
        if let Some(link) = &mut self.link {
            for i in 0..session.names.len() {
                link.guest.forget_manual(i);
            }
            if let Some(stream) = &link.stream {
                let _ = stream.shutdown(Shutdown::Both);
            }
        }
        session.stop_all();
        why.clone_into(&mut self.said);
    }

    /// Welcomes chat apps on [`CHAT_PORT`].
    pub fn listen(
        &mut self,
        session: &Session,
        options: &Options,
        folder: &Path,
    ) -> anyhow::Result<()> {
        install(folder)?;
        let guest = new_guest(session, options, folder)?;
        let Ok(mut link) = Link::at(guest, CHAT_PORT, session) else {
            bail!("Port {CHAT_PORT} is in use: is Robo-Sim open twice?");
        };
        let file = folder.join(CHAT_TOKEN);
        if let Err(e) = write_secret(&file, link.token()) {
            bail!("Could not write {}: {e}", file.display());
        }
        CHAT_WHO.clone_into(&mut link.who);
        self.link = Some(link);
        self.folder = folder.to_path_buf();
        self.said.clear();
        Ok(())
    }

    /// Turns chat apps away.
    pub fn close(&mut self, session: &mut Session) {
        if self.connected() {
            session.stop_all();
        }
        // Its token is of no use any more.
        if self.link.take().is_some() {
            let _ = std::fs::remove_file(self.folder.join(CHAT_TOKEN));
        }
        self.moved.clear();
        // Chat apps drive the real robots again only once the switch is on.
        self.leave.take_back();
    }

    /// Ends the chat app's connection. It connects again when it next uses a
    /// tool.
    pub fn disconnect(&mut self) {
        let stream = self.link.as_ref().and_then(|link| link.stream.as_ref());
        if let Some(stream) = stream {
            let _ = stream.shutdown(Shutdown::Both);
        }
    }
}

/// Answers the AI chat app, while no program drives the robot. It drives
/// real robots only while the user lets it, and only those let drive.
pub fn serve_chats(
    mut chats: ResMut<Chats>,
    programs: Res<Programs>,
    mut session: ResMut<Session>,
    options: Res<Options>,
    mut first: ResMut<FirstMove>,
) {
    let chats = &mut *chats;
    let Some(link) = &mut chats.link else {
        return;
    };
    // A chat app that left: the robot stops, and the next one is welcome.
    if link.stream.is_some() && link.closed.load(Ordering::Relaxed) {
        link.stream = None;
        // The next one that shows the token is welcome.
        link.chosen.store(false, Ordering::Relaxed);
        link.until = None;
        link.exporting = None;
        locked(&link.lines).clear();
        chats.moved.clear();
        session.stop_all();
    }
    // The simulation started again, or another robot or scene took its
    // place: the chat app goes on with the new one.
    if link.generation != session.generation {
        let was_real = std::mem::replace(&mut link.real, session.is_real());
        link.generation = session.generation;
        link.skip_failures(&session);
        chats.moved.clear();
        if let Some(stream) = &link.stream {
            // Real robots came, went or changed: the chat app connects
            // afresh when it next uses a tool, and real robots stop.
            if was_real || link.real {
                let _ = stream.shutdown(Shutdown::Both);
                locked(&link.lines).clear();
                link.until = None;
                if was_real {
                    session.stop_all();
                }
                REAL_CHANGED.clone_into(&mut chats.said);
                return;
            }
            match new_guest(&session, &options, &chats.folder) {
                Ok(guest) => (link.guest, link.lead) = (guest, session.chosen()),
                Err(e) => {
                    // It connects again, and starts afresh, when it next
                    // uses a tool.
                    chats.said = format!("{e:#}");
                    let _ = stream.shutdown(Shutdown::Both);
                    return;
                }
            }
            // A step that waited ends at once, in the new simulation.
            if link.until.is_some() {
                link.until = Some(0.0);
            }
        }
    }
    if link.stream.is_none() {
        link.accept();
        if link.stream.is_none() {
            return;
        }
        // Each chat starts afresh, with the robot and scene shown now.
        link.skip_failures(&session);
        match new_guest(&session, &options, &chats.folder) {
            Ok(guest) => (link.guest, link.lead) = (guest, session.chosen()),
            Err(e) => chats.said = format!("{e:#}"),
        }
        chats.moved.clear();
        chats.heard = None;
        // It is asked again before it first moves a real robot.
        link.leave.clear();
        session.paused = false;
    }
    while let Ok((mut other, _)) = link.listener.accept() {
        let _ = other.set_nonblocking(false);
        let _ = writeln!(other, "{CHAT_BUSY}");
    }
    // Real robots, without the user's leave: nothing is answered but that.
    if session.is_real() && !chats.leave.given(&session) {
        if chats.moved.iter().any(Option::is_some) {
            chats.end_real(&mut session, TAKEN_BACK);
            return;
        }
        refuse(link);
        return;
    }
    if programs.runs() {
        // What fails is the program's, and so is the driving.
        link.skip_failures(&session);
        link.driving.fill(None);
        // Nobody watches the chat while the program runs: the real robots
        // that it moved stop, but for those that the program drives now.
        if chats.moved.iter().any(Option::is_some) {
            let program = programs.job.as_ref().and_then(|job| job.link.as_ref());
            for (i, then) in chats.moved.iter_mut().enumerate() {
                if then.take().is_none() {
                    continue;
                }
                link.guest.forget_manual(i);
                let taken = program.is_some_and(|p| p.has_moved(i));
                if !taken && let Some(body) = session.body_of(i) {
                    body.driver.stop();
                }
            }
        }
        return;
    }
    if session.is_real() {
        let (moved, heard) = (&mut chats.moved, &mut chats.heard);
        if watch_real(link, moved, heard, &session) {
            chats.end_real(&mut session, STOPPED_BY_HAND);
            return;
        }
    }
    link.serve(&mut session, false, &mut first);
    link.plot(&mut session);
}

/// Answers each line of the chat app that waits, and a step that it waits
/// for, with [`NOT_LET`].
fn refuse(link: &mut Link) {
    let Some(stream) = &mut link.stream else {
        return;
    };
    if link.until.take().is_some() {
        let _ = writeln!(stream, "{NOT_LET}");
    }
    while locked(&link.lines).pop_front().is_some() {
        let _ = writeln!(stream, "{NOT_LET}");
    }
}

/// Watches what the chat app does with real robots, before its lines are
/// answered: which robots it moves, and those stop once it asks nothing for
/// a moment and waits for no step. True when somebody stopped one of them,
/// or took it over: the chat's driving ends then.
fn watch_real(
    link: &mut Link,
    moved: &mut Vec<Option<u32>>,
    heard: &mut Option<Instant>,
    session: &Session,
) -> bool {
    moved.resize(session.names.len(), None);
    for (i, then) in moved.iter().enumerate() {
        if then.is_some_and(|o| o != session.orders_of(i)) {
            return true;
        }
    }
    let lines = locked(&link.lines);
    for line in lines.iter().filter(|line| moves(line)) {
        // What the user did not allow moves nothing.
        if let Ok(i) = link.guest.robot_for(line)
            && link.leave.get(i) != Some(&Leave::Refused)
            && let Some(then) = moved.get_mut(i)
            && then.is_none()
        {
            *then = Some(session.orders_of(i));
        }
    }
    let asked = !lines.is_empty() || link.until.is_some();
    drop(lines);
    let now = Instant::now();
    if asked {
        *heard = Some(now);
        return false;
    }
    if heard.is_none_or(|h| now.duration_since(h) < QUIET) {
        return false;
    }
    // It went quiet: what it moved stops.
    for (i, then) in moved.iter_mut().enumerate() {
        if then.take().is_some() {
            link.guest.forget_manual(i);
            if let Some(body) = session.body_of(i) {
                body.driver.stop();
            }
        }
    }
    false
}

/// Whether `line` asks a robot to move, its arms, its head or its tool to
/// work, or its lights to change: as robo-serve counts it.
fn moves(line: &str) -> bool {
    robo_models::serve::gives_work(line)
}

/// Writes the `token` to `path`, where only the user may read it on systems
/// whose files say so; elsewhere, as the user's own data folder is.
fn write_secret(path: &Path, token: &str) -> std::io::Result<()> {
    let temp = path.with_extension("tmp");
    let _ = std::fs::remove_file(&temp);
    let written = write_private(&temp, token);
    let written = written.and_then(|()| std::fs::rename(&temp, path));
    if written.is_err() {
        let _ = std::fs::remove_file(&temp);
    }
    written
}

/// Writes `text` to a new file at `path`, which only the user may read on
/// systems whose files say so.
fn write_private(path: &Path, text: &str) -> std::io::Result<()> {
    let mut options = std::fs::OpenOptions::new();
    options.write(true).create_new(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.mode(0o600);
    }
    options.open(path)?.write_all(text.as_bytes())
}

#[cfg(test)]
mod tests {
    use super::*;
    use robo_sim::Scene;
    use serde_json::{Value, json};
    use std::sync::mpsc::Receiver;
    use std::time::{Duration, Instant};

    /// A program's end of the connection: what it sends, and the answers
    /// that came.
    struct Program {
        stream: TcpStream,
        answers: Receiver<String>,
    }

    /// Asks what `line` asks, as a program does, and lets the app answer, as
    /// each frame does, until the answer comes.
    fn ask(link: &mut Link, session: &mut Session, program: &mut Program, line: &str) -> Value {
        writeln!(program.stream, "{line}").unwrap();
        let start = Instant::now();
        loop {
            assert!(start.elapsed() < Duration::from_secs(40), "{line}");
            std::thread::sleep(Duration::from_millis(20));
            session.advance(0.02);
            link.serve(session, false, &mut FirstMove::default());
            if let Ok(answer) = program.answers.try_recv() {
                return serde_json::from_str(&answer).unwrap();
            }
        }
    }

    /// Connects to `link` as a program does, and shows `token` first if
    /// given.
    fn connect(link: &Link, token: Option<&str>) -> std::io::Result<Program> {
        let mut stream = TcpStream::connect(("127.0.0.1", link.port()?))?;
        if let Some(token) = token {
            writeln!(stream, "{}", json!({ "token": token }))?;
        }
        let (send, answers) = std::sync::mpsc::channel();
        let reader = stream.try_clone()?;
        std::thread::spawn(move || {
            for line in BufReader::new(reader).lines().map_while(Result::ok) {
                if send.send(line).is_err() {
                    return;
                }
            }
        });
        Ok(Program { stream, answers })
    }

    /// Lets the app take connections for a while, as each frame does, and
    /// says whether it took one.
    fn taken(link: &mut Link) -> bool {
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(2) {
            link.accept();
            if link.stream.is_some() {
                return true;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        false
    }

    /// Where the state says that the robot is: x and y.
    fn at(state: &Value) -> [f64; 2] {
        let xy = |i: usize| state["position"][i].as_f64().unwrap_or(f64::NAN);
        [xy(0), xy(1)]
    }

    #[test]
    fn a_program_drives_real_robots_by_name() -> anyhow::Result<()> {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let scene = Scene::load(root.join("scenes/empty.toml"))?;
        let amr = root.join("robots/amr.toml");
        let mut session = Session::practise(&amr, &scene)?;
        session.connect_another(&amr, &scene, None, true, None)?;
        // Each is let move, as the Drive page does for the chosen one.
        session.drive(&scene, 0.5, true, None, false)?;
        session.choose(0);
        session.drive(&scene, 0.5, true, None, false)?;
        let start = Instant::now();
        let ready = |s: &Session, i: usize| s.body_of(i).is_some_and(|b| b.driving && !b.lost);
        while !(ready(&session, 0) && ready(&session, 1)) {
            assert!(start.elapsed() < Duration::from_secs(90), "too slow");
            std::thread::sleep(Duration::from_millis(20));
            session.advance(0.02);
        }
        let mut guest = Guest::new(session.cfg_of(0).clone(), scene.clone())?;
        guest.add_robot("amr", session.cfg_of(1).clone())?;
        let mut link = Link::new(guest, &session)?;
        let token = link.token().to_owned();
        let mut program = connect(&link, Some(&token))?;
        let (link, session, program) = (&mut link, &mut session, &mut program);

        let of_amr = r#"{"do": "state", "robot": "amr"}"#;
        let state = ask(link, session, program, of_amr);
        assert_eq!(state["ok"], true, "{state}");
        assert_eq!(state["state"]["real"], true);
        assert_eq!(state["state"]["robots"], json!(["main", "amr"]));
        // A goal for the second moves only the second.
        let go = r#"{"do": "go", "to": [1.0, 1.0, 0.0], "robot": "amr"}"#;
        assert_eq!(ask(link, session, program, go)["ok"], true);
        let step = r#"{"do": "step", "seconds": 0.1}"#;
        let mut there = false;
        for _ in 0..400 {
            // A step waits as long in real time.
            let first = ask(link, session, program, step);
            let [x, y] = at(&first["state"]);
            let moved = x.hypot(y) > 0.15;
            assert!(!moved, "the first moved: {first}");
            let second = ask(link, session, program, of_amr);
            let [x, y] = at(&second["state"]);
            if (x - 1.0).hypot(y - 1.0) < 0.3 {
                there = true;
                break;
            }
        }
        assert!(there, "the second did not get there");
        let stop = r#"{"do": "stop", "robot": "amr"}"#;
        assert_eq!(ask(link, session, program, stop)["ok"], true);
        // What only a simulation does is refused plainly.
        let carry = ask(link, session, program, r#"{"do": "carry"}"#);
        assert_eq!(carry["ok"], false);
        let why = carry["error"].as_str().unwrap_or_default();
        assert!(why.contains("simulated"), "{why}");
        let nobody = r#"{"do": "state", "robot": "nobody"}"#;
        assert_eq!(ask(link, session, program, nobody)["ok"], false);
        Ok(())
    }

    #[test]
    fn only_the_program_with_the_token_is_answered() -> anyhow::Result<()> {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let scene = Scene::load(root.join("scenes/empty.toml"))?;
        let mut session = Session::simulate(&root.join("robots/amr.toml"), &scene)?;
        let guest = Guest::new(session.cfg_of(0).clone(), scene)?;
        let mut link = Link::new(guest, &session)?;
        let token = link.token().to_owned();
        assert_eq!(token.len(), 32);
        // Without the token, or with another, the app goes on listening.
        let _silent = connect(&link, None)?;
        let wrong = connect(&link, Some("0123456789abcdef0123456789abcdef"))?;
        assert!(!taken(&mut link));
        let mut gone = String::new();
        let mut reader = BufReader::new(wrong.stream.try_clone()?);
        assert_eq!(reader.read_line(&mut gone)?, 0, "{gone}");
        // The program that shows it is answered.
        let mut program = connect(&link, Some(&token))?;
        assert!(taken(&mut link));
        let state = ask(&mut link, &mut session, &mut program, r#"{"do": "state"}"#);
        assert_eq!(state["ok"], true, "{state}");
        Ok(())
    }

    #[test]
    fn a_line_too_long_ends_the_connection() -> anyhow::Result<()> {
        let listener = TcpListener::bind(("127.0.0.1", 0))?;
        let mut stream = TcpStream::connect(listener.local_addr()?)?;
        let (accepted, _) = listener.accept()?;
        let (lines, closed) = (Mutex::default(), AtomicBool::new(false));
        let long = "x".repeat(MAX_LINE as usize + 10);
        // On a thread of its own, as more than fits in the connection.
        std::thread::spawn(move || {
            let text = format!("{{\"do\": \"state\"}}\n{{\"token\": \"t\"}}\n{long}\nlast\n");
            let _ = stream.write_all(text.as_bytes());
        });
        listen(BufReader::new(accepted), &lines, &closed);
        assert!(closed.load(Ordering::Relaxed));
        // The token line is no request; nothing after the long one comes.
        let waiting = locked(&lines);
        assert_eq!(*waiting, [r#"{"do": "state"}"#]);
        Ok(())
    }

    #[test]
    fn the_app_knows_how_a_program_drives() -> anyhow::Result<()> {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let scene = Scene::load(root.join("scenes/empty.toml"))?;
        let mut session = Session::simulate(&root.join("robots/amr.toml"), &scene)?;
        let guest = Guest::new(session.cfg_of(0).clone(), scene)?;
        let mut link = Link::new(guest, &session)?;
        let token = link.token().to_owned();
        let mut program = connect(&link, Some(&token))?;
        assert_eq!(link.driven(0), None);
        let drive = r#"{"do": "drive", "linear": [0.2, 0.0, 0.0], "turn": 0.0}"#;
        let answer = ask(&mut link, &mut session, &mut program, drive);
        assert_eq!(answer["ok"], true, "{answer}");
        let twist = link.driven(0).unwrap_or_default();
        assert!(twist.linear[0] > 0.0, "{twist:?}");
        // Somebody stopped it: the program no longer drives it.
        session.stop();
        link.serve(&mut session, false, &mut FirstMove::default());
        assert_eq!(link.driven(0), None);
        Ok(())
    }

    #[test]
    fn a_web_page_is_turned_away() -> anyhow::Result<()> {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let scene = Scene::load(root.join("scenes/empty.toml"))?;
        let session = Session::simulate(&root.join("robots/amr.toml"), &scene)?;
        let guest = Guest::new(session.cfg_of(0).clone(), scene)?;
        let mut link = Link::new(guest, &session)?;
        // What a browser sends first: its connection ends at once.
        let mut page = TcpStream::connect(("127.0.0.1", link.port()?))?;
        let request = "POST / HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n{\"do\": \"state\"}\n";
        page.write_all(request.as_bytes())?;
        assert!(!taken(&mut link));
        let mut gone = String::new();
        let read = BufReader::new(page).read_line(&mut gone);
        assert!(matches!(read, Ok(0) | Err(_)), "{gone}");
        assert!(locked(&link.lines).is_empty());
        Ok(())
    }

    #[test]
    fn the_token_is_written_for_the_user() -> anyhow::Result<()> {
        let name = format!("robo-chat-token-{}", std::process::id());
        let folder = std::env::temp_dir().join(name);
        std::fs::create_dir_all(&folder)?;
        let file = folder.join(CHAT_TOKEN);
        write_secret(&file, "old")?;
        write_secret(&file, "0123")?;
        assert_eq!(std::fs::read_to_string(&file)?, "0123");
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = std::fs::metadata(&file)?.permissions().mode();
            assert_eq!(mode & 0o077, 0, "{mode:o}");
        }
        std::fs::remove_dir_all(&folder)?;
        Ok(())
    }

    #[test]
    fn what_moves_a_robot_is_known() {
        assert!(moves(
            r#"{"do": "drive", "linear": [0.1, 0, 0], "turn": 0}"#
        ));
        assert!(moves(r#"{"do": "go", "to": [1, 1, 0], "robot": "amr"}"#));
        assert!(moves(r#"{"do": "tool_on"}"#));
        assert!(moves(r#"{"do": "body", "name": "wave"}"#));
        assert!(moves(r#"{"do": "pan_tilt", "pan": 10, "tilt": 0}"#));
        assert!(moves(r#"{"do": "look_at", "at": [1, 0, 0]}"#));
        assert!(moves(r#"{"do": "light", "on": true}"#));
        assert!(!moves(r#"{"do": "state"}"#));
        assert!(!moves(r#"{"do": "stop"}"#));
        assert!(!moves(r#"{"do": "step", "seconds": 1}"#));
        assert!(!moves("not json"));
    }

    #[test]
    fn the_app_says_why_a_step_failed() {
        let said = stopped("found no 'piano'");
        assert_eq!(said, "The mission stopped: found no 'piano'.");
    }
}
