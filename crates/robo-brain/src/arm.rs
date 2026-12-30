//! Moves an arm's tool to a pose, around obstacles.

use crate::collision::{ArmBody, Outline};
use crate::kinematics::Chain;
use crate::planner::{self, blend};
use crate::{Brain, SENSOR_TIMEOUT, State};
use anyhow::ensure;
use nalgebra::{Isometry3, Quaternion, UnitQuaternion};
use robo_msgs::{
    Arm, Command, Fitted, JointState, JointTrajectory, JointTrajectoryPoint, Obstacle, Pose,
    Sensors, Time, Tool, ToolKind, ToolName,
};

const POINTS_PER_SECOND: f64 = 20.0;
/// Every joint must get this close for a motion to count as done, in rad.
const ARRIVED: f64 = 0.005;
/// An arm that holds out a load may sag this far, in rad, and still be where
/// it was sent: it stopped short, but nothing holds it.
const SAGGED: f64 = 0.03;
/// How long changing the tool takes, in seconds.
const SWITCH_TIME: f64 = 0.2;
/// The tool's steps along a straight line, in metres.
const LINE_STEP: f64 = 0.01;
/// How far the tool turns in a step along a straight line, at most, in rad.
const LINE_TURN: f64 = 0.05;
/// The most that a joint may turn from one step of a line to the next, in rad.
const LINE_JUMP: f64 = 0.2;
/// Why a pose cannot be called "home".
const HOME_TAKEN: &str = "'home' is the arm's home already: give the pose another name.";

struct Motion {
    target: Vec<f64>,
    started: f64,
    duration: f64,
    path: Vec<[f64; 3]>,
}

pub struct ArmBrain {
    /// How it finds a way for its joints.
    planner: robo_msgs::ArmPlanner,
    chain: Chain,
    /// The names of the joints of `chain` in messages: as the URDF has them,
    /// or for an arm that a robot carries beside its first, "<arm>/<joint>".
    names: Vec<String>,
    body: ArmBody,
    speed: f64,
    joints: Option<Vec<f64>>,
    joints_at: f64,
    goal: Option<Pose>,
    /// Joint angles to go to, such as those of a pose with a name.
    joint_goal: Option<Vec<f64>>,
    /// The poses with a name, "home" first.
    poses: Vec<(String, Vec<f64>)>,
    /// The goal is reached along a straight line.
    straight: bool,
    stop: bool,
    motion: Option<Motion>,
    state: State,
    reason: Option<String>,
    /// Every tool that can be fitted, which one is, and whether it is on.
    tools: Vec<Tool>,
    fitted: usize,
    on: bool,
    /// Another tool to fit, once the arm stands still.
    switch: Option<usize>,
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
        let tools = cfg.tools();
        for g in tools.iter().filter_map(|t| t.fingers.as_ref()) {
            ensure!(
                g.open.len() == g.joints.len() && g.closed.len() == g.joints.len(),
                "the gripper needs one 'open' and one 'closed' position per joint"
            );
        }
        for (name, angles) in &cfg.poses {
            ensure!(
                angles.len() == chain.limits.len(),
                "the pose '{name}' has {} values, but the arm has {} joints",
                angles.len(),
                chain.limits.len()
            );
        }
        let poses = (cfg.pose_names().into_iter())
            .filter_map(|name| Some((name.to_owned(), cfg.pose(name)?.to_vec())))
            .collect();
        let fitted = cfg.start_index();
        let body = ArmBody::of(cfg, &chain)?;
        Ok(Self {
            planner: robo_msgs::ArmPlanner::default(),
            names: chain.limits.iter().map(|l| l.name.clone()).collect(),
            chain,
            speed: cfg.speed,
            body,
            joints: None,
            joints_at: f64::NEG_INFINITY,
            goal: None,
            joint_goal: None,
            poses,
            straight: false,
            stop: false,
            motion: None,
            state: State::NoSensors,
            reason: None,
            tools,
            fitted,
            on: false,
            switch: None,
            grip: None,
            gripping: None,
        })
    }

    /// Finds the ways for its joints with `planner`.
    pub fn with(mut self, planner: robo_msgs::ArmPlanner) -> Self {
        self.planner = planner;
        self
    }

    /// One of the arms that a robot carries beside its first, called `arm`:
    /// its joints go by "<arm>/<joint>" in messages.
    pub fn called(mut self, arm: &str) -> Self {
        for (name, limit) in self.names.iter_mut().zip(&self.chain.limits) {
            *name = format!("{arm}/{}", limit.name);
        }
        self
    }

    /// Where its parts are now, in a frame in which its base is at `base`,
    /// for another arm on the same robot to keep clear of. None while its
    /// joints are not known.
    pub(crate) fn outline(&self, base: &Isometry3<f64>) -> Option<Outline> {
        Some(self.body.outline(self.joints.as_deref()?, base))
    }

    /// Keeps clear of the other arms of the robot that carries it, as their
    /// `outline`s from its base give them, from now on.
    pub(crate) fn keep_clear_of(&mut self, others: Vec<Outline>) {
        self.body.keep_clear_of(others, self.joints.as_deref());
    }

    /// The arm is carried by a robot whose body is `body`, a box from the
    /// arm's base, which the arm keeps clear of.
    pub fn carried_by(&mut self, body: Obstacle) {
        self.body.carried_by(body);
    }

    /// The scene, from the arm's base, which is at `frame` in the scene's
    /// frame. `new`: another scene, rather than the same one seen from where
    /// the base stands now. What the gripper holds, it keeps.
    pub fn set_scene(&mut self, obstacles: &[Obstacle], frame: &Isometry3<f64>, new: bool) {
        let q = self.joints.as_deref();
        self.body.set_scene(obstacles, frame, new, q);
    }

    /// Where a motion from `from` begins: it may have stopped a little
    /// closer to something than planned, and then it backs off first.
    fn start_from(&self, from: &[f64]) -> Result<Vec<f64>, String> {
        let free = |q: &[f64]| self.body.is_free(q);
        let Some(start) = planner::nearest_free(from, &self.chain.limits, free) else {
            let contact = self.body.contact(from, 1.0).unwrap_or_default();
            return Err(format!("Too close already: {contact}."));
        };
        if let Some(contact) = self.body.contact(from, 0.3) {
            return Err(format!("Too close already: {contact}."));
        }
        Ok(start)
    }

    /// To these joint angles, around everything it knows about, its own
    /// links included.
    fn plan_joints(&self, from: &[f64], to: &[f64]) -> Result<Vec<Vec<f64>>, String> {
        let free = |q: &[f64]| self.body.is_free(q);
        let start = self.start_from(from)?;
        let beyond = (to.iter().zip(&self.chain.limits))
            .find(|(q, l)| **q < l.min - ARRIVED || **q > l.max + ARRIVED);
        if let Some((_, l)) = beyond {
            let (min, max) = (l.min, l.max);
            let name = &l.name;
            return Err(format!(
                "The pose is beyond what {name} can turn: {min:.2} to {max:.2} rad."
            ));
        }
        if !free(to) {
            let contact = self.body.contact(to, 1.0).unwrap_or_default();
            return Err(format!("Something is in the way of the pose: {contact}."));
        }
        let levers = self.body.levers();
        let limits = &self.chain.limits;
        let path = planner::plan_by(self.planner, &start, to, limits, &levers, free);
        let mut path = path.ok_or("There is no free way to the pose.")?;
        if start != from {
            path.insert(0, from.to_vec());
        }
        Ok(path)
    }

    /// Around everything it knows about, its own links included.
    fn plan(&self, from: &[f64], goal: &Pose) -> Result<Vec<Vec<f64>>, String> {
        let free = |q: &[f64]| self.body.is_free(q);
        let start = self.start_from(from)?;
        let to = self.chain.solve(goal, &start, free).ok_or_else(|| {
            match self.chain.solve(goal, &start, |_| true) {
                Some(q) => format!(
                    "Something is in the way there: {}.",
                    self.body.contact(&q, 1.0).unwrap_or_default()
                ),
                None => "The arm cannot reach this point.".into(),
            }
        })?;
        let levers = self.body.levers();
        let limits = &self.chain.limits;
        let path = planner::plan_by(self.planner, &start, &to, limits, &levers, free);
        let mut path = path.ok_or("There is no free way to this point.")?;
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

    /// The tool along a straight line to `goal`, like MoveL in ABB's RAPID.
    /// Every point on the way must be within reach and free. The tool turns
    /// evenly on the way, from where it points now to where the goal points.
    fn straight(&mut self, from: &[f64], goal: &Pose, now: f64) -> Result<Command, String> {
        let start = self.chain.tool(from);
        let a: [f64; 3] = start.translation.vector.into();
        let b = goal.position;
        let length = (0..3).map(|k| (b[k] - a[k]).powi(2)).sum::<f64>().sqrt();
        let turn = goal.has_orientation().then(|| {
            let [x, y, z, w] = goal.orientation;
            UnitQuaternion::from_quaternion(Quaternion::new(w, x, y, z))
        });
        let angle = turn.map_or(0.0, |r| start.rotation.angle_to(&r));
        let steps = (length / LINE_STEP).max(angle / LINE_TURN);
        let n = steps.ceil().max(1.0) as usize;
        let mut stops = vec![from.to_vec()];
        // Between the stops too, no link may pass through anything.
        let levers = self.body.levers();
        let free = |q: &[f64]| self.body.is_free(q);
        for i in 1..=n {
            let s = i as f64 / n as f64;
            let mut pose = *goal;
            pose.position = [0, 1, 2].map(|k| a[k] + s * (b[k] - a[k]));
            if let Some(r) = turn {
                // Half a turn has no one way: then it turns at once.
                let c = start.rotation.try_slerp(&r, s, 1e-9).unwrap_or(r).coords;
                pose.orientation = [c.x, c.y, c.z, c.w];
            }
            let last = &stops[i - 1];
            let Some(q) = self.chain.solve_near(&pose, last) else {
                return Err("The arm cannot reach every point of this line.".into());
            };
            let jump = (q.iter().zip(last))
                .map(|(x, y)| (x - y).abs())
                .fold(0.0, f64::max);
            if jump > LINE_JUMP {
                return Err("The arm would turn over on the way. Use a normal move.".into());
            }
            if !self.body.is_free(&q) {
                let contact = self.body.contact(&q, 1.0).unwrap_or_default();
                return Err(format!("Something is in the way of the line: {contact}."));
            }
            if !planner::is_clear(last, &q, &levers, &free) {
                return Err("Something is in the way of the line.".into());
            }
            stops.push(q);
        }
        // As fast as the slowest joint allows over the whole way.
        let joints = self.chain.limits.iter().enumerate();
        let duration = joints
            .map(|(j, l)| {
                let travel: f64 = stops.windows(2).map(|w| (w[1][j] - w[0][j]).abs()).sum();
                1.875 * travel / (l.speed * self.speed)
            })
            .fold(0.2, f64::max);
        let count = (duration * POINTS_PER_SECOND).ceil() as usize;
        let (mut points, mut path) = (Vec::new(), Vec::new());
        for i in 1..=count {
            let s = i as f64 / count as f64;
            // Minimum jerk along the line, as in `start`.
            let along = n as f64 * s * s * s * (10.0 + s * (6.0 * s - 15.0));
            let k = (along.floor() as usize).min(n - 1);
            let positions = blend(&stops[k], &stops[k + 1], along - k as f64);
            path.push(self.chain.tool(&positions).translation.vector.into());
            points.push(JointTrajectoryPoint {
                positions,
                time_from_start: Time::from_secs(s * duration),
                ..Default::default()
            });
        }
        let target = stops.last().expect("a line has stops").clone();
        self.motion = Some(Motion {
            target,
            started: now,
            duration,
            path,
        });
        self.state = State::Moving;
        Ok(self.trajectory(points))
    }

    /// The joint angles of the pose with this name, or why there are none.
    fn named(&self, name: &str) -> Result<&[f64], String> {
        if let Some((_, q)) = self.poses.iter().find(|(n, _)| n == name) {
            return Ok(q.as_slice());
        }
        let names: Vec<&str> = (self.poses.iter())
            .map(|(n, _)| n.as_str())
            .filter(|n| *n != robo_msgs::HAND_POSE)
            .collect();
        let names = names.join(", ");
        Err(format!("This arm has no pose '{name}', only {names}."))
    }

    /// A zero stamp in the header means "start now" to ROS controllers.
    fn trajectory(&self, points: Vec<JointTrajectoryPoint>) -> Command {
        Command::Trajectory(JointTrajectory {
            joint_names: self.names.clone(),
            points,
            ..Default::default()
        })
    }

    /// `think` with the joints at `q`, which are fresh.
    fn act(&mut self, now: f64, q: &[f64]) -> Option<Command> {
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
                positions: q.to_vec(),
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
            && self.joint_goal.is_none()
            && let Some(i) = self.switch.take()
        {
            // What the old tool held stays where it is.
            self.body.release(q);
            (self.fitted, self.on) = (i, false);
            self.chain.set_tool(&self.tools[i]);
            self.gripping = Some(now + SWITCH_TIME);
            self.state = State::Moving;
            return Some(Command::UseTool(ToolName::new(&self.tools[i].name).ok()?));
        }
        if self.motion.is_none()
            && self.goal.is_none()
            && self.joint_goal.is_none()
            && let Some(close) = self.grip.take()
        {
            let kind = self.tools[self.fitted].kind;
            if kind == ToolKind::None {
                self.state = State::Blocked;
                self.reason = Some(match self.tools.len() {
                    1 => "This arm has no gripper in its robot file.".into(),
                    _ => "No tool is fitted, so there is no gripper: fit one first.".into(),
                });
                return None;
            }
            // What it carries keeps clear of obstacles too.
            if close && kind.takes() {
                self.body
                    .hold(q, self.chain.tool(q).translation.vector.into());
            } else if !close {
                self.body.release(q);
            }
            self.on = close;
            self.gripping = Some(now + kind.switch_time());
            self.state = State::Moving;
            return Some(Command::Gripper(close));
        }
        let planned = if let Some(goal) = self.goal.take() {
            Some(if std::mem::take(&mut self.straight) {
                self.straight(q, &goal, now)
            } else {
                self.plan(q, &goal).map(|stops| self.start(stops, now))
            })
        } else if let Some(to) = self.joint_goal.take() {
            let stops = self.plan_joints(q, &to);
            Some(stops.map(|stops| self.start(stops, now)))
        } else {
            None
        };
        if let Some(planned) = planned {
            return match planned {
                Ok(command) => {
                    self.reason = None;
                    Some(command)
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
                self.motion = None;
                if error < SAGGED {
                    self.state = State::Reached;
                } else {
                    // Something holds the arm. Do not keep pushing.
                    self.state = State::Blocked;
                    self.reason = Some("Something holds the arm.".into());
                    self.stop = true;
                }
            }
        }
        None
    }
}

impl Brain for ArmBrain {
    fn sense(&mut self, sensors: &Sensors, now: f64) {
        let Some(msg) = &sensors.joints else { return };
        let names = self.names.iter().map(String::as_str);
        if let Some(q) = msg.positions_of(names) {
            self.joints = Some(q);
            self.joints_at = now;
        }
    }

    fn set_goal(&mut self, goal: Pose) {
        self.goal = Some(goal);
        self.joint_goal = None;
        self.straight = false;
        self.state = State::Moving;
    }

    fn go_to_pose(&mut self, name: &str) -> Result<(), String> {
        match self.named(name).map(<[f64]>::to_vec) {
            Ok(q) => {
                self.goal = None;
                self.joint_goal = Some(q);
                self.state = State::Moving;
                Ok(())
            }
            Err(why) => {
                self.reason = Some(why.clone());
                self.state = State::Blocked;
                Err(why)
            }
        }
    }

    fn pose_joints(&self, name: &str) -> Result<JointState, String> {
        Ok(JointState {
            name: self.names.clone(),
            position: self.named(name)?.to_vec(),
            ..Default::default()
        })
    }

    fn add_pose(&mut self, name: &str, angles: &[f64]) -> Result<(), String> {
        if name == robo_msgs::HOME_POSE {
            return Err(HOME_TAKEN.into());
        }
        let joints = self.chain.limits.len();
        if angles.len() != joints || angles.iter().any(|v| !v.is_finite()) {
            return Err(format!(
                "The pose '{name}' needs {joints} angles, one per joint."
            ));
        }
        let q = angles.to_vec();
        match self.poses.iter().position(|(n, _)| n == name) {
            Some(i) => self.poses[i].1 = q,
            None => {
                // "home" stays first, and the others in the order of their
                // names, as the robot's file has them.
                let rest = &self.poses[1..];
                let at = 1 + rest.partition_point(|(n, _)| n.as_str() < name);
                self.poses.insert(at, (name.to_owned(), q));
            }
        }
        Ok(())
    }

    fn set_line(&mut self, goal: Pose) {
        self.set_goal(goal);
        self.straight = true;
    }

    fn set_obstacles(&mut self, obstacles: &[Obstacle]) {
        let frame = Isometry3::identity();
        self.set_scene(obstacles, &frame, true);
    }

    fn grip(&mut self, close: bool) {
        self.grip = Some(close);
        self.state = State::Moving;
    }

    fn use_tool(&mut self, name: ToolName) {
        match self.tools.iter().position(|t| t.name == name.as_str()) {
            Some(i) => {
                self.switch = Some(i);
                self.state = State::Moving;
            }
            None => {
                let names: Vec<&str> = self.tools.iter().map(|t| t.name.as_str()).collect();
                let names = names.join(", ");
                self.reason = Some(format!("This arm has no tool '{name}', only {names}."));
                self.state = State::Blocked;
            }
        }
    }

    fn tool(&self) -> Option<Fitted> {
        let name = ToolName::new(&self.tools.get(self.fitted)?.name).ok()?;
        Some(Fitted { name, on: self.on })
    }

    fn joints_for(&self, goal: &Pose) -> Result<JointState, String> {
        let Some(from) = self.joints.as_deref() else {
            return Err("The arm's joints are not known yet.".into());
        };
        let free = |q: &[f64]| self.body.is_free(q);
        let Some(position) = self.chain.solve(goal, from, free) else {
            return Err(match self.chain.solve(goal, from, |_| true) {
                Some(q) => format!(
                    "Something is in the way there: {}.",
                    self.body.contact(&q, 1.0).unwrap_or_default()
                ),
                None => "The arm cannot reach this point.".into(),
            });
        };
        Ok(JointState {
            name: self.names.clone(),
            position,
            ..Default::default()
        })
    }

    fn cancel(&mut self) {
        self.goal = None;
        self.joint_goal = None;
        self.grip = None;
        self.switch = None;
        self.gripping = None;
        // A hold that a stop asked for stays asked for: a second cancel
        // before the next think must not lose it.
        self.stop |= self.motion.take().is_some();
        self.state = State::Idle;
    }

    fn think(&mut self, now: f64) -> Option<Command> {
        let fresh = now - self.joints_at < SENSOR_TIMEOUT;
        let Some(q) = self.joints.take_if(|_| fresh) else {
            // An arm that loses its connection finishes or stops by itself.
            self.state = State::NoSensors;
            return None;
        };
        // Lent to `act` rather than copied, and put back.
        let command = self.act(now, &q);
        self.joints = Some(q);
        command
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
