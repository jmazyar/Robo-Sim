//! How a running program, or an AI chat app, talks to the app: lines of JSON
//! over a local connection, answered with the simulation in the view.

use super::Programs;
use super::python::install;
use crate::Options;
use crate::files::locked;
use crate::session::Session;
use anyhow::{bail, ensure};
use bevy::prelude::*;
use robo_models::serve::{Answer, Guest};
use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Write};
use std::net::{Shutdown, TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

/// Where AI chat apps reach the app, through `python/robosim_mcp.py`.
pub const CHAT_PORT: u16 = 47447;
/// The answer to a second chat app, while one is connected.
const CHAT_BUSY: &str = "{\"ok\": false, \"error\": \"Another AI chat uses Robo-Sim now. \
                         Disconnect it in AI settings.\"}";
/// How the app begins to say why a step of the simulated robot failed.
const STOPPED: &str = "The mission stopped: ";
const CHATS_REAL: &str = "A real robot is connected, so AI chats no longer drive here. Run \
                          robosim_mcp.py --real for it: see docs/chat-apps.md.";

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
    /// The simulation that it drives, as [`Session::generation`] counts: a
    /// higher one is another simulation.
    pub(super) generation: u32,
    /// The failed steps of each robot that the program was told of, by its
    /// number, as [`Session::failures_of`] counts.
    failures: Vec<u32>,
}

impl Link {
    /// Listens on any free port, for a program that drives the simulation
    /// of `session`.
    pub(super) fn new(guest: Guest, session: &Session) -> std::io::Result<Self> {
        Self::at(guest, 0, session)
    }

    /// Listens on `port`, or on any free one for 0.
    fn at(guest: Guest, port: u16, session: &Session) -> std::io::Result<Self> {
        let listener = TcpListener::bind(("127.0.0.1", port))?;
        listener.set_nonblocking(true)?;
        let mut link = Self {
            listener,
            stream: None,
            lines: Arc::default(),
            guest,
            until: None,
            closed: Arc::default(),
            generation: session.generation,
            failures: Vec::new(),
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

    pub(super) fn port(&self) -> std::io::Result<u16> {
        Ok(self.listener.local_addr()?.port())
    }

    /// Takes the program's connection, once it comes.
    fn accept(&mut self) {
        let Ok((stream, _)) = self.listener.accept() else {
            return;
        };
        let lines = Arc::clone(&self.lines);
        let closed = Arc::clone(&self.closed);
        if let (Ok(()), Ok(reader)) = (stream.set_nonblocking(false), stream.try_clone()) {
            closed.store(false, Ordering::Relaxed);
            std::thread::spawn(move || {
                for line in BufReader::new(reader).lines().map_while(Result::ok) {
                    locked(&lines).push_back(line);
                }
                closed.store(true, Ordering::Relaxed);
            });
            self.stream = Some(stream);
        }
    }

    /// Draws what the program plotted in the Graphs window.
    pub(super) fn plot(&mut self, session: &mut Session) {
        let Some((runner, _)) = session.for_program() else {
            return;
        };
        let time = runner.sim.time();
        if let Some(values) = self.guest.take_plots() {
            session.from_program.add_more(time, values);
        }
    }

    /// Answers what the program asked, as far as the simulation has come.
    /// While `held`, its requests wait for their answers.
    pub(super) fn serve(&mut self, session: &mut Session, held: bool) {
        self.hear_failures(session);
        if self.stream.is_none() {
            self.accept();
        }
        let Some(stream) = &mut self.stream else {
            return;
        };
        // A real robot's lines wait.
        if held || session.is_real() {
            return;
        }
        if let Some(until) = self.until {
            let Some((runner, seen)) = session.for_program_of(self.guest.asked()) else {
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
            // For the robot that it names, which has sensors of its own.
            let robot = match self.guest.robot_for(&line) {
                Ok(robot) => robot,
                Err(reply) => {
                    let _ = writeln!(stream, "{reply}");
                    continue;
                }
            };
            let Some((runner, seen)) = session.for_program_of(robot) else {
                return;
            };
            match self.guest.answer(runner, seen, &line) {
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

/// What answers a program: the robot and the scene shown now. Its photos go
/// in the `captures` folder of Robo-Sim's data `folder`.
pub(super) fn new_guest(
    session: &Session,
    options: &Options,
    folder: &Path,
) -> anyhow::Result<Guest> {
    let mut guest = Guest::new(session.cfg_of(0).clone(), options.scene()?)?;
    for (i, name) in session.names.iter().enumerate().skip(1) {
        guest.add_robot(name, session.cfg_of(i).clone())?;
    }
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

/// AI chat apps, such as Cursor, VS Code and Windsurf, that see and drive the
/// robot in the view, one at a time.
#[derive(Resource, Default)]
pub struct Chats {
    link: Option<Link>,
    /// Robo-Sim's data folder, where chat apps' photos go.
    folder: PathBuf,
    /// What went wrong, or what was done.
    pub said: String,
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

    /// Welcomes chat apps on [`CHAT_PORT`].
    pub fn listen(
        &mut self,
        session: &Session,
        options: &Options,
        folder: &Path,
    ) -> anyhow::Result<()> {
        ensure!(!session.is_real(), CHATS_REAL);
        install(folder)?;
        let guest = new_guest(session, options, folder)?;
        let Ok(link) = Link::at(guest, CHAT_PORT, session) else {
            bail!("Port {CHAT_PORT} is in use: is Robo-Sim open twice?");
        };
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
        self.link = None;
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

/// Answers the AI chat app, while no program drives the robot.
pub fn serve_chats(
    mut chats: ResMut<Chats>,
    programs: Res<Programs>,
    mut session: ResMut<Session>,
    options: Res<Options>,
) {
    let chats = &mut *chats;
    if chats.link.is_some() && session.is_real() {
        chats.close(&mut session);
        chats.said = CHATS_REAL.to_owned();
        return;
    }
    let Some(link) = &mut chats.link else {
        return;
    };
    // A chat app that left: the robot stops, and the next one is welcome.
    if link.stream.is_some() && link.closed.load(Ordering::Relaxed) {
        link.stream = None;
        link.until = None;
        locked(&link.lines).clear();
        session.stop_all();
    }
    // The simulation started again, or another robot or scene took its
    // place: the chat app goes on with the new one.
    if link.generation != session.generation {
        link.generation = session.generation;
        link.skip_failures(&session);
        if let Some(stream) = &link.stream {
            match new_guest(&session, &options, &chats.folder) {
                Ok(guest) => link.guest = guest,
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
            Ok(guest) => link.guest = guest,
            Err(e) => chats.said = format!("{e:#}"),
        }
        session.paused = false;
    }
    while let Ok((mut other, _)) = link.listener.accept() {
        let _ = other.set_nonblocking(false);
        let _ = writeln!(other, "{CHAT_BUSY}");
    }
    if programs.runs() {
        // What fails is the program's.
        link.skip_failures(&session);
    } else {
        link.serve(&mut session, false);
        link.plot(&mut session);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_app_says_why_a_step_failed() {
        let said = stopped("found no 'piano'");
        assert_eq!(said, "The mission stopped: found no 'piano'.");
    }
}
