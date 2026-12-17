//! What is running: a simulation, or a real robot with its digital twin. Both
//! use the same brain.

use crate::graphs::History;
use bevy::prelude::Resource;
use robo_brain::kinematics::Chain;
use robo_brain::{Brain, State, make_brain};
use robo_link::{Address, RobotLink};
use robo_msgs::{LaserScan, Odometry, Pose, RobotConfig, RobotKind, Sensors};
use robo_sim::suite::Suite;
use robo_sim::{Faults, Runner, STEPS_PER_SECOND, Scene, Simulation};
use std::path::Path;
use std::time::{Duration, Instant};

#[allow(clippy::large_enum_variant)] // there is only ever one
enum Mode {
    Simulated {
        run: Runner,
        /// Simulated time that is still owed, in seconds.
        due: f64,
    },
    Real {
        robot: Box<dyn RobotLink>,
        brain: Box<dyn Brain>,
        twin: Box<Simulation>,
        start: Instant,
        thought_at: f64,
        heard_at: Option<f64>,
    },
}

#[derive(Clone, Copy)]
pub struct ArmInfo {
    /// In metres.
    pub reach: f64,
    /// Where the tool is in the home position.
    pub tool: [f64; 3],
}

#[derive(Resource)]
pub struct Session {
    pub cfg: RobotConfig,
    pub arm: Option<ArmInfo>,
    pub scene_name: String,
    mode: Mode,
    pub paused: bool,
    /// How many simulated seconds pass per real second.
    pub pace: f64,
    /// Counts up when the 3D objects must be built again.
    pub generation: u32,
    pub odom: Option<Odometry>,
    pub scan: Option<LaserScan>,
    pub joints: Vec<(String, f64)>,
    pub goal: Option<[f64; 3]>,
    pub error: Option<String>,
    pub history: History,
}

impl Session {
    pub fn simulate(robot: &Path, scene: &Scene) -> anyhow::Result<Self> {
        let cfg = RobotConfig::load(robot)?;
        let run = Runner::new(&cfg, scene)?;
        Self::new(cfg, scene.name.clone(), Mode::Simulated { run, due: 0.0 })
    }

    /// Repeats one run of a test suite exactly.
    pub fn replay(suite: &Suite, seed: u64) -> anyhow::Result<Self> {
        let cfg = RobotConfig::load(&suite.robot)?;
        let run = suite.prepare(&cfg, &Scene::load(&suite.scene)?, seed)?;
        let name = format!("{}, seed {seed}", suite.name);
        let mode = Mode::Simulated {
            run: run.runner,
            due: 0.0,
        };
        Self::new(cfg, name, mode)
    }

    pub fn set_faults(&mut self, faults: Faults) {
        if let Mode::Simulated { run, .. } = &mut self.mode {
            run.sim.set_faults(faults);
        }
    }

    /// `speed` is the fraction of the robot's speed limits to use.
    pub fn connect(
        robot: &Path,
        scene: &Scene,
        address: &Address,
        speed: f64,
    ) -> anyhow::Result<Self> {
        let mut cfg = RobotConfig::load(robot)?;
        cfg.slow_down(speed);
        let mut brain = make_brain(&cfg)?;
        brain.set_obstacles(&scene.obstacles(&cfg)?);
        let mode = Mode::Real {
            robot: robo_link::connect(&cfg, address)?,
            brain,
            twin: Box::new(Simulation::new(&cfg, scene)?),
            start: Instant::now(),
            thought_at: f64::NEG_INFINITY,
            heard_at: None,
        };
        Self::new(cfg, scene.name.clone(), mode)
    }

    fn new(cfg: RobotConfig, scene_name: String, mode: Mode) -> anyhow::Result<Self> {
        let arm = match &cfg.kind {
            RobotKind::Arm(a) => {
                let chain = Chain::of(a)?;
                let tool = chain.tool(&a.home).translation.vector.into();
                Some(ArmInfo {
                    reach: chain.reach(),
                    tool,
                })
            }
            _ => None,
        };
        Ok(Self {
            arm,
            cfg,
            scene_name,
            mode,
            paused: false,
            pace: 1.0,
            generation: 0,
            odom: None,
            scan: None,
            joints: Vec::new(),
            goal: None,
            error: None,
            history: History::default(),
        })
    }

    /// Takes over from `old` in the window.
    pub fn replace(&mut self, mut new: Session) {
        new.generation = self.generation + 1;
        new.pace = self.pace;
        *self = new;
    }

    pub fn is_real(&self) -> bool {
        matches!(self.mode, Mode::Real { .. })
    }

    /// Seconds since anything was heard from the real robot.
    pub fn silence(&self) -> Option<f64> {
        match &self.mode {
            Mode::Real {
                start, heard_at, ..
            } => heard_at.map(|t| start.elapsed().as_secs_f64() - t),
            Mode::Simulated { .. } => None,
        }
    }

    /// What the real robot reports about itself.
    pub fn robot_status(&self) -> Option<String> {
        match &self.mode {
            Mode::Real { robot, .. } => robot.status(),
            Mode::Simulated { .. } => None,
        }
    }

    pub fn can_land(&self) -> bool {
        let drone = matches!(self.cfg.kind, RobotKind::Drone(_));
        drone && matches!(&self.mode, Mode::Real { robot, .. } if robot.can_land())
    }

    pub fn land(&mut self) {
        self.stop();
        if let Mode::Real { robot, .. } = &mut self.mode
            && let Err(e) = robot.land()
        {
            self.error = Some(format!("{e:#}"));
        }
    }

    pub fn sim(&self) -> &Simulation {
        match &self.mode {
            Mode::Simulated { run, .. } => &run.sim,
            Mode::Real { twin, .. } => twin,
        }
    }

    pub fn brain(&self) -> &dyn Brain {
        match &self.mode {
            Mode::Simulated { run, .. } => &*run.brain,
            Mode::Real { brain, .. } => &**brain,
        }
    }

    fn brain_mut(&mut self) -> &mut dyn Brain {
        match &mut self.mode {
            Mode::Simulated { run, .. } => &mut *run.brain,
            Mode::Real { brain, .. } => &mut **brain,
        }
    }

    pub fn is_arm(&self) -> bool {
        self.arm.is_some()
    }

    pub fn go(&mut self, position: [f64; 3]) {
        let mut goal = Pose::at(position);
        if self.is_arm() {
            // The tool points straight down.
            goal.orientation = [0.0, 1.0, 0.0, 0.0];
        }
        self.goal = Some(position);
        if let Mode::Simulated { run, .. } = &mut self.mode {
            run.goals.clear();
            run.goal = None;
        }
        self.brain_mut().set_goal(goal);
    }

    /// Goes there after the goals it already has. Only in the simulation.
    pub fn go_later(&mut self, position: [f64; 3]) {
        if self.goal.is_none() || self.is_real() {
            self.go(position);
        } else if let Mode::Simulated { run, .. } = &mut self.mode {
            run.goal = self.goal.map(Pose::at);
            run.goals.push_back(Pose::at(position));
        }
    }

    /// The goals after the current one.
    pub fn later(&self) -> Vec<[f64; 3]> {
        match &self.mode {
            Mode::Simulated { run, .. } => run.goals.iter().map(|g| g.position).collect(),
            Mode::Real { .. } => Vec::new(),
        }
    }

    pub fn stop(&mut self) {
        self.goal = None;
        if let Mode::Simulated { run, .. } = &mut self.mode {
            run.goals.clear();
            run.goal = None;
        }
        self.brain_mut().cancel();
    }

    /// Simulates a little while it is paused.
    pub fn step(&mut self) {
        if !self.is_real() {
            let pace = std::mem::replace(&mut self.pace, 1.0);
            self.paused = false;
            self.advance(0.05);
            self.paused = true;
            self.pace = pace;
        }
    }

    /// Where the robot is, as far as its brain knows.
    pub fn pose(&self) -> Option<Pose> {
        let measured = self.odom.as_ref().map(|o| o.pose);
        self.brain().pose().or(measured)
    }

    /// What the graphs show.
    fn measure(&mut self) {
        let now = match &self.mode {
            Mode::Simulated { run, .. } => run.sim.time(),
            Mode::Real { start, .. } => start.elapsed().as_secs_f64(),
        };
        let mut values = Vec::new();
        if self.is_arm() {
            for (name, q) in self.joints.iter().take(8) {
                values.push((format!("{name} deg"), q.to_degrees()));
            }
        } else if let Some(odom) = &self.odom {
            let [x, y, z] = odom.twist.linear;
            let speed = (x * x + y * y + z * z).sqrt();
            values.push(("Speed m/s".into(), speed));
            values.push(("Turning deg/s".into(), odom.twist.angular[2].to_degrees()));
            if let Some(scan) = &self.scan {
                let nearest = scan.hits().map(|[x, y]| x.hypot(y)).reduce(f64::min);
                let nearest = nearest.unwrap_or(f64::NAN);
                values.push(("Nearest obstacle m".into(), nearest));
            }
            if let (false, Some(pose)) = (self.is_real(), self.pose()) {
                let (a, b) = (pose.position, self.sim().truth().pose.position);
                let off = (a[0] - b[0]).hypot(a[1] - b[1]);
                values.push(("Error of its position m".into(), off));
            }
        }
        if !values.is_empty() {
            self.history.add(now, values);
        }
    }

    /// Call once per frame with the time since the last one.
    pub fn advance(&mut self, dt: f64) {
        let result = match &mut self.mode {
            Mode::Simulated { .. } if self.paused => return,
            Mode::Simulated { run, due } => {
                let mut seen = Sensors::default();
                let step = 1.0 / STEPS_PER_SECOND as f64;
                // A slow computer simulates slower instead of freezing.
                *due = (*due + dt * self.pace).min(0.1 * self.pace.max(1.0));
                let limit = Instant::now() + Duration::from_millis(25);
                let mut result = Ok(());
                while *due >= step && Instant::now() < limit {
                    *due -= step;
                    match run.step() {
                        Ok(Some(s)) => seen.update(s),
                        Ok(None) => {}
                        Err(e) => {
                            result = Err(e);
                            break;
                        }
                    }
                }
                result.map(|()| seen)
            }
            Mode::Real {
                robot,
                brain,
                twin,
                start,
                thought_at,
                heard_at,
            } => {
                let now = start.elapsed().as_secs_f64();
                let seen = robot.sensors();
                if seen.odom.is_some() || seen.joints.is_some() {
                    *heard_at = Some(now);
                }
                brain.sense(&seen, now);
                twin.mirror(&seen);
                twin.animate(dt as f32);
                if now - *thought_at >= 0.045 {
                    *thought_at = now;
                    brain
                        .think(now)
                        .map_or(Ok(()), |cmd| robot.send(&cmd))
                        .map(|()| seen)
                } else {
                    Ok(seen)
                }
            }
        };
        match result {
            Ok(seen) => {
                self.odom = seen.odom.or(self.odom.take());
                self.scan = seen.scan.or(self.scan.take());
                if let Some(j) = seen.joints {
                    self.joints = j.name.into_iter().zip(j.position).collect();
                }
            }
            Err(e) => {
                self.error = Some(format!("{e:#}"));
                // With a real robot, the next command must still go out.
                self.paused = !self.is_real();
            }
        }
        self.measure();
        let reached = self.brain().state() == State::Reached;
        if let Mode::Simulated { run, .. } = &mut self.mode {
            let more = !run.goals.is_empty();
            if let Some(goal) = run.goal {
                self.goal = Some(goal.position);
            }
            if !more {
                // The last one is like a goal that was clicked.
                run.goal = None;
            } else if reached {
                return;
            }
        }
        if reached && !self.is_arm() {
            self.goal = None;
        }
    }
}
