//! Moves an arm's tool to a pose, around obstacles.

use crate::collision::ArmBody;
use crate::kinematics::Chain;
use crate::planner::{self, blend};
use crate::{Brain, SENSOR_TIMEOUT, State};
use anyhow::ensure;
use robo_msgs::{
    Arm, Command, JointTrajectory, JointTrajectoryPoint, Obstacle, Pose, Sensors, Time,
};

const POINTS_PER_SECOND: f64 = 20.0;
/// Every joint must get this close for a motion to count as done, in rad.
const ARRIVED: f64 = 0.005;
/// How long a gripper takes to open or close, in seconds.
const GRIP_TIME: f64 = 0.8;

struct Motion {
    target: Vec<f64>,
    started: f64,
    duration: f64,
    path: Vec<[f64; 3]>,
}

pub struct ArmBrain {
    chain: Chain,
    body: ArmBody,
    speed: f64,
    joints: Option<Vec<f64>>,
    joints_at: f64,
    goal: Option<Pose>,
    stop: bool,
    motion: Option<Motion>,
    state: State,
    reason: Option<String>,
    has_gripper: bool,
    /// To close (true) or open, once the arm stands still.
    grip: Option<bool>,
    /// The gripper moves until then.
    gripping: Option<f64>,
}

impl ArmBrain {
    pub fn new(cfg: &Arm) -> anyhow::Result<Self> {
        let chain = Chain::of(cfg)?;
        ensure!(
            cfg.home.len() == chain.limits.len(),
            "'home' has {} values, but the arm has {} joints",
            cfg.home.len(),
            chain.limits.len()
        );
        if let Some(g) = &cfg.gripper {
            ensure!(
                g.open.len() == g.joints.len() && g.closed.len() == g.joints.len(),
                "the gripper needs one 'open' and one 'closed' position per joint"
            );
        }
        let body = ArmBody::load(&cfg.urdf, &chain, &cfg.home)?;
        Ok(Self {
            chain,
            speed: cfg.speed,
            body,
            joints: None,
            joints_at: f64::NEG_INFINITY,
            goal: None,
            stop: false,
            motion: None,
            state: State::NoSensors,
            reason: None,
            has_gripper: cfg.gripper.is_some(),
            grip: None,
            gripping: None,
        })
    }

    /// Around everything it knows about, its own links included.
    fn plan(&self, from: &[f64], goal: &Pose) -> Result<Vec<Vec<f64>>, String> {
        let free = |q: &[f64]| self.body.is_free(q);
        // It may have stopped a little closer to something than planned. Then
        // it backs off first.
        let Some(start) = planner::nearest_free(from, free) else {
            let contact = self.body.contact(from, 1.0).unwrap_or_default();
            return Err(format!("Too close already: {contact}."));
        };
        if let Some(contact) = self.body.contact(from, 0.3) {
            return Err(format!("Too close already: {contact}."));
        }
        let to = self.chain.solve(goal, &start, free).ok_or_else(|| {
            match self.chain.solve(goal, &start, |_| true) {
                Some(q) => format!(
                    "Something is in the way there: {}.",
                    self.body.contact(&q, 1.0).unwrap_or_default()
                ),
                None => "The arm cannot reach this point.".into(),
            }
        })?;
        let mut path = planner::plan(&start, &to, &self.chain.limits, free)
            .ok_or("There is no free way to this point.")?;
        if start != from {
            path.insert(0, from.to_vec());
        }
        Ok(path)
    }

    fn start(&mut self, stops: Vec<Vec<f64>>, now: f64) -> Command {
        let mut points = Vec::new();
        let mut path = Vec::new();
        let mut t0 = 0.0;
        for pair in stops.windows(2) {
            let (a, b) = (&pair[0], &pair[1]);
            // A minimum-jerk motion peaks at 1.875 times its average speed.
            let duration = (a.iter().zip(b).zip(&self.chain.limits))
                .map(|((a, b), l)| 1.875 * (b - a).abs() / (l.speed * self.speed))
                .fold(0.2, f64::max);
            let n = (duration * POINTS_PER_SECOND).ceil() as usize;
            for i in 1..=n {
                let s = i as f64 / n as f64;
                let pos = s * s * s * (10.0 + s * (6.0 * s - 15.0));
                let vel = 30.0 * s * s * (1.0 - s) * (1.0 - s) / duration;
                let positions = blend(a, b, pos);
                path.push(self.chain.tool(&positions).translation.vector.into());
                points.push(JointTrajectoryPoint {
                    velocities: a.iter().zip(b).map(|(a, b)| (b - a) * vel).collect(),
                    positions,
                    time_from_start: Time::from_secs(t0 + s * duration),
                    ..Default::default()
                });
            }
            t0 += duration;
        }
        let target = stops.last().expect("a plan has stops").clone();
        self.motion = Some(Motion {
            target,
            started: now,
            duration: t0,
            path,
        });
        self.state = State::Moving;
        self.trajectory(points)
    }

    /// A zero stamp in the header means "start now" to ROS controllers.
    fn trajectory(&self, points: Vec<JointTrajectoryPoint>) -> Command {
        Command::Trajectory(JointTrajectory {
            joint_names: self.chain.limits.iter().map(|l| l.name.clone()).collect(),
            points,
            ..Default::default()
        })
    }
}

impl Brain for ArmBrain {
    fn sense(&mut self, sensors: &Sensors, now: f64) {
        let Some(msg) = &sensors.joints else { return };
        // Robots may report joints in any order, and more than the arm's.
        let find = |name: &str| {
            let i = msg.name.iter().position(|n| n == name)?;
            msg.position.get(i).copied()
        };
        if let Some(q) = self.chain.limits.iter().map(|l| find(&l.name)).collect() {
            self.joints = Some(q);
            self.joints_at = now;
        }
    }

    fn set_goal(&mut self, goal: Pose) {
        self.goal = Some(goal);
        self.state = State::Moving;
    }

    fn set_obstacles(&mut self, obstacles: &[Obstacle]) {
        self.body.set_obstacles(obstacles);
    }

    fn grip(&mut self, close: bool) {
        self.grip = Some(close);
        self.state = State::Moving;
    }

    fn cancel(&mut self) {
        self.goal = None;
        self.grip = None;
        self.gripping = None;
        self.stop = self.motion.take().is_some();
        self.state = State::Idle;
    }

    fn think(&mut self, now: f64) -> Option<Command> {
        let Some(q) = self
            .joints
            .clone()
            .filter(|_| now - self.joints_at < SENSOR_TIMEOUT)
        else {
            // An arm that loses its connection finishes or stops by itself.
            self.state = State::NoSensors;
            return None;
        };
        if self.state == State::NoSensors {
            self.state = if self.motion.is_some() {
                State::Moving
            } else {
                State::Idle
            };
        }
        if std::mem::take(&mut self.stop) {
            return Some(self.trajectory(vec![JointTrajectoryPoint {
                velocities: vec![0.0; q.len()],
                positions: q,
                time_from_start: Time::from_secs(0.2),
                ..Default::default()
            }]));
        }
        if let Some(until) = self.gripping {
            if now < until {
                return None;
            }
            self.gripping = None;
            self.state = State::Reached;
        }
        if self.motion.is_none()
            && self.goal.is_none()
            && let Some(close) = self.grip.take()
        {
            if !self.has_gripper {
                self.state = State::Blocked;
                self.reason = Some("This arm has no gripper in its robot file.".into());
                return None;
            }
            self.gripping = Some(now + GRIP_TIME);
            self.state = State::Moving;
            return Some(Command::Gripper(close));
        }
        if let Some(goal) = self.goal.take() {
            return match self.plan(&q, &goal) {
                Ok(stops) => {
                    self.reason = None;
                    Some(self.start(stops, now))
                }
                Err(reason) => {
                    self.reason = Some(reason);
                    self.stop = self.motion.take().is_some();
                    self.state = State::Blocked;
                    None
                }
            };
        }
        if let Some(m) = &self.motion
            && self.state == State::Moving
            && now - m.started > m.duration
        {
            let error = q
                .iter()
                .zip(&m.target)
                .map(|(a, b)| (a - b).abs())
                .fold(0.0, f64::max);
            if error < ARRIVED {
                self.state = State::Reached;
                self.motion = None;
            } else if now - m.started > m.duration + 2.0 {
                // Something holds the arm. Do not keep pushing.
                self.state = State::Blocked;
                self.reason = Some("Something holds the arm.".into());
                self.motion = None;
                self.stop = true;
            }
        }
        None
    }

    fn state(&self) -> State {
        self.state
    }

    fn reason(&self) -> Option<&str> {
        self.reason
            .as_deref()
            .filter(|_| self.state == State::Blocked)
    }

    fn path(&self) -> Vec<[f64; 3]> {
        self.motion.as_ref().map_or(Vec::new(), |m| m.path.clone())
    }
}
