//! What is running: a simulation, or a real robot with its digital twin. Both
//! use the same brain.

use bevy::prelude::Resource;
use robo_brain::kinematics::Chain;
use robo_brain::{Brain, State, make_brain};
use robo_link::{Address, RobotLink};
use robo_msgs::{LaserScan, Odometry, Pose, RobotConfig, RobotKind, Sensors};
use robo_sim::{Runner, STEPS_PER_SECOND, Scene, Simulation};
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
}

impl Session {
    pub fn simulate(robot: &Path, scene: &Path) -> anyhow::Result<Self> {
        let cfg = RobotConfig::load(robot)?;
        let scene = Scene::load(scene)?;
        let run = Runner::new(&cfg, &scene)?;
        Self::new(cfg, scene.name, Mode::Simulated { run, due: 0.0 })
    }

    /// `speed` is the fraction of the robot's speed limits to use.
    pub fn connect(
        robot: &Path,
        scene: &Path,
        address: &Address,
        speed: f64,
    ) -> anyhow::Result<Self> {
        let mut cfg = RobotConfig::load(robot)?;
        cfg.slow_down(speed);
        let scene = Scene::load(scene)?;
        let mut brain = make_brain(&cfg)?;
        brain.set_obstacles(&scene.obstacles(&cfg)?);
        let mode = Mode::Real {
            robot: robo_link::connect(&cfg, address)?,
            brain,
            twin: Box::new(Simulation::new(&cfg, &scene)?),
            start: Instant::now(),
            thought_at: f64::NEG_INFINITY,
            heard_at: None,
        };
        Self::new(cfg, scene.name, mode)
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
        self.brain_mut().set_goal(goal);
    }

    pub fn stop(&mut self) {
        self.goal = None;
        self.brain_mut().cancel();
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
                        Ok(Some(s)) => keep_latest(&mut seen, s),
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
        if self.brain().state() == State::Reached && !self.is_arm() {
            self.goal = None;
        }
    }
}

fn keep_latest(all: &mut Sensors, new: Sensors) {
    all.odom = new.odom.or(all.odom.take());
    all.scan = new.scan.or(all.scan.take());
    all.joints = new.joints.or(all.joints.take());
}
