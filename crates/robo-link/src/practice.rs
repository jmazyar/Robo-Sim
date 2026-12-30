//! A simulated robot on the network, which looks like a real one.

use crate::{Address, Frame, ToBrain};
use robo_msgs::{Connection, RobotConfig};
use robo_sim::{STEPS_PER_SECOND, Scene, Simulation};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// Simulates in real time and talks to a brain, until `go_on` says no. `origin`
/// makes the robot count its position from there.
pub fn act_as_robot(
    sim: &mut Simulation,
    brain: &ToBrain,
    origin: Option<Frame>,
    mut go_on: impl FnMut(&Simulation) -> bool,
) -> anyhow::Result<()> {
    let (start, before) = (Instant::now(), sim.time());
    while go_on(sim) {
        if let Some(cmd) = brain.command()
            && let Err(e) = sim.command(&cmd)
        {
            eprintln!("Ignored a command: {e}");
        }
        // The grippers of the arms beside the first, on their own topics.
        if let Some((arm, close)) = brain.other_arm_tool()
            && let Err(e) = sim.arm_tool_on_of(0, arm, close)
        {
            eprintln!("Ignored a command: {e}");
        }
        if let Some(mut sensors) = sim.step() {
            if let (Some(frame), Some(odom)) = (origin, &mut sensors.odom) {
                odom.pose = frame.place(&odom.pose);
            }
            brain.send(&sensors)?;
        }
        let due = Duration::from_secs_f64(sim.time() - before);
        // Sleeping for every step is too coarse; catch up a few at a time.
        if let Some(wait) = due.checked_sub(start.elapsed())
            && wait > Duration::from_millis(1000 / STEPS_PER_SECOND as u64)
        {
            std::thread::sleep(wait);
        }
    }
    Ok(())
}

/// A virtual robot to practise with, on a thread of its own.
pub struct Practice {
    end: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Practice {
    /// Also returns the robot file and the address to connect with.
    pub fn start(cfg: &RobotConfig, scene: &Scene) -> anyhow::Result<(Self, RobotConfig, Address)> {
        Self::start_as(cfg, scene, "practice")
    }

    /// The same, with its topics under `namespace`: several virtual robots
    /// at once need one each, or they would hear each other.
    pub fn start_as(
        cfg: &RobotConfig,
        scene: &Scene,
        namespace: &str,
    ) -> anyhow::Result<(Self, RobotConfig, Address)> {
        // Whatever the real robot speaks, this one speaks ROS 2.
        let cfg = RobotConfig {
            connection: Connection::Ros2,
            ..cfg.clone()
        };
        // A free port, which nobody else takes in the meantime.
        let port = std::net::TcpListener::bind("127.0.0.1:0")?
            .local_addr()?
            .port();
        let at = format!("tcp/127.0.0.1:{port}");
        let here = |connect, listen| Address {
            connect,
            listen,
            namespace: namespace.to_owned(),
        };
        let brain = ToBrain::connect(&cfg, &here(None, Some(at.clone())))?;
        let mut sim = Simulation::new(&cfg, scene)?;
        // Like real robots, it counts from where it was switched on.
        let origin = Frame::standing_at([0.0; 3], &sim.truth().pose);
        let end = Arc::new(AtomicBool::new(false));
        let ended = end.clone();
        let thread = std::thread::Builder::new().name("practice".into());
        let thread = thread.spawn(move || {
            let go_on = |_: &Simulation| !ended.load(Ordering::Relaxed);
            let _ = act_as_robot(&mut sim, &brain, Some(origin), go_on);
        })?;
        let practice = Self {
            end,
            thread: Some(thread),
        };
        Ok((practice, cfg, here(Some(at), None)))
    }
}

impl Drop for Practice {
    fn drop(&mut self) {
        self.end.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}
