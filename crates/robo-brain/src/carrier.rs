//! Robots that carry arms, such as a robot dog with an arm on its back, or a
//! base with a left and a right arm: the base drives as any other robot's
//! does, and each arm moves its tool as an arm robot does, one at a time,
//! while the base stands still.

use crate::arm::ArmBrain;
use crate::collision::Outline;
use crate::kinematics::Chain;
use crate::navigator::Navigator;
use crate::{Brain, GridMap, State, Workings};
use anyhow::Context;
use nalgebra::{Isometry3, Point3, Quaternion, UnitQuaternion, Vector3};
use robo_msgs::STOW_POSE;
use robo_msgs::{
    Arm, ArmPlanner, Command, Fitted, JointState, Obstacle, ObstacleShape, Pose, Sensors, ToolName,
    Twist,
};
use std::collections::VecDeque;

/// Why the arm does not move, while the brain does not know where the robot
/// is, and so where the arm is.
const UNPLACED: &str = "Where the robot is, is not known yet.";
/// The robot moved more than this, in metres or radians, since the arm was
/// last told what is around it.
const MOVED: f64 = 0.01;
/// How far from a point the base of an arm is to stand, as a share of the
/// arm's reach, when the robot drives up to the point for the arm to reach
/// it: tried in this order.
const REACH_SHARES: [f64; 4] = [0.55, 0.4, 0.7, 0.25];

/// What the robot does by itself, one after the other, for an order that
/// takes more than one part of it: see `Carrier::jobs`.
#[derive(Clone, Copy)]
enum Job {
    /// Arm `k` folds into its pose "stow".
    Stow(usize),
    /// The base drives there.
    Drive(Pose),
    /// The tool of arm `k` goes to the pose, in the world, along a straight
    /// line.
    Line(usize, Pose),
}

/// Which part of the robot the last order was for: the base, or one of its
/// arms, by its place among them, the first arm first.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Part {
    Base,
    Arm(usize),
}

/// One of the arms that the robot carries.
struct Carried {
    brain: ArmBrain,
    /// What programs and the app call it: see `Arm::called`.
    name: String,
    /// Where the arm's base sits on the robot: from the floor below the
    /// robot's centre, x ahead, y left, z up.
    mount: Isometry3<f64>,
    /// Where the arm's base was when it was told what is around it last.
    told_at: Option<Isometry3<f64>>,
    /// The arm has not been told of the robot's `obstacles` yet.
    fresh: bool,
    /// Its kinematics, to find out whether it reaches a point from a spot.
    chain: Chain,
    /// Its joint values at start-up, to search from.
    home: Vec<f64>,
    /// It folds into its pose "stow" before the robot drives.
    stow_to_drive: bool,
}

pub struct Carrier {
    base: Navigator,
    /// The first arm first, then the others in the robot file's order.
    arms: Vec<Carried>,
    /// How far the robot's body, and the arms with it, is below where it is
    /// when the robot stands, such as while it sits.
    drop: f64,
    part: Part,
    /// The base is to be stopped, before an arm moves.
    halt: bool,
    /// The arm cannot move, as it is not known where the robot is.
    unplaced: bool,
    /// What the robot knows of the scene, in the world.
    obstacles: Vec<Obstacle>,
    /// What it does next, by itself, once the part that works now has
    /// reached its goal: such as driving up to a point that an arm is to
    /// reach and then reaching it, or folding the arms before it drives.
    jobs: VecDeque<Job>,
}

impl Carrier {
    /// `base` drives the robot; `arms` are the arms that it carries, its
    /// first one first. `body`: the robot's length, width and height, from
    /// the floor below its centre. Each arm keeps clear of that body, of the
    /// floor and of the other arms, but may reach below its base beside the
    /// robot.
    pub fn new(
        base: Navigator,
        arms: &[&Arm],
        planner: ArmPlanner,
        body: [f64; 3],
    ) -> anyhow::Result<Self> {
        anyhow::ensure!(!arms.is_empty(), "a robot that carries arms needs one");
        let mut carried = Vec::with_capacity(arms.len());
        for (k, arm) in arms.iter().enumerate() {
            let [x, y, z] = arm.mount;
            let turn = Vector3::z() * arm.mount_yaw.to_radians();
            let mount = Isometry3::new(Vector3::new(x, y, z), turn);
            let called = || format!("in the arm '{}'", arm.called());
            let mut brain = ArmBrain::new(arm).with_context(called)?.with(planner);
            let chain = Chain::of(arm).with_context(called)?;
            add_stow(&mut brain, arm, &chain).with_context(called)?;
            // The others' joints go by their name.
            if k > 0 {
                brain = brain.called(&arm.name);
            }
            if body.iter().all(|v| *v > 0.0) {
                let middle = mount.inverse_transform_point(&Point3::new(0.0, 0.0, body[2] / 2.0));
                brain.carried_by(Obstacle {
                    position: middle.coords.into(),
                    yaw: -arm.mount_yaw.to_radians(),
                    shape: ObstacleShape::Box(body),
                    loose: false,
                });
            }
            carried.push(Carried {
                brain,
                name: arm.called().to_owned(),
                mount,
                told_at: None,
                fresh: false,
                chain,
                home: arm.home.clone(),
                stow_to_drive: arm.stow_to_drive,
            });
        }
        Ok(Self {
            base,
            arms: carried,
            drop: 0.0,
            part: Part::Base,
            halt: false,
            unplaced: false,
            obstacles: Vec::new(),
            jobs: VecDeque::new(),
        })
    }

    /// The arms that fold before the robot drives, to fold them.
    fn stows(&self) -> impl Iterator<Item = Job> + '_ {
        let stow = |(k, a): (usize, &Carried)| a.stow_to_drive.then_some(Job::Stow(k));
        self.arms.iter().enumerate().filter_map(stow)
    }

    /// Starts the next of `jobs`, if there is one.
    fn next_job(&mut self) {
        let Some(job) = self.jobs.pop_front() else {
            return;
        };
        match job {
            Job::Stow(k) => {
                self.work(k);
                // An arm that cannot fold says why, and the robot stays.
                if self.arms[k].brain.go_to_pose(STOW_POSE).is_err() {
                    self.jobs.clear();
                }
            }
            Job::Drive(goal) => {
                for arm in &mut self.arms {
                    arm.brain.cancel();
                }
                self.part = Part::Base;
                self.unplaced = false;
                self.base.set_goal(goal);
            }
            Job::Line(k, goal) => match self.work(k) {
                Some(base) => self.arms[k].brain.set_line(to_arm(&base, &goal)),
                None => self.unplaced = true,
            },
        }
    }

    /// Moves the tool of arm `k` to `goal`, in the world, along a straight
    /// line, while the base stands still. When the arm cannot reach it from
    /// where the robot stands, the robot first drives up to it, to a spot
    /// from which the arm reaches it, and folds the arms that fold to drive.
    fn reach(&mut self, k: usize, goal: Pose) {
        self.jobs.clear();
        if let Some(spot) = self.spot_to_reach(k, &goal) {
            let stows: Vec<Job> = self.stows().collect();
            self.jobs.extend(stows);
            self.jobs.push_back(Job::Drive(spot));
        }
        self.jobs.push_back(Job::Line(k, goal));
        self.next_job();
    }

    /// Where the robot is to stand, facing `goal`, for arm `k` to reach it,
    /// when the arm cannot reach it from where the robot stands now. None
    /// when it can, when it is not known where the robot is, and when no
    /// spot on the way to the goal is any better.
    fn spot_to_reach(&self, k: usize, goal: &Pose) -> Option<Pose> {
        let arm = &self.arms[k];
        let reaches = |base: &Isometry3<f64>| {
            let local = to_arm(base, goal);
            arm.chain.solve(&local, &arm.home, |_| true).is_some()
        };
        if reaches(&self.arm_base(k)?) {
            return None;
        }
        let [x, y, _] = self.base.pose()?.position;
        let [gx, gy, _] = goal.position;
        let heading = (gy - y).atan2(gx - x);
        let (sin, cos) = heading.sin_cos();
        let m = arm.mount.translation.vector;
        let reach = arm.chain.reach();
        REACH_SHARES.iter().find_map(|share| {
            // The arm's base that far before the goal, and the robot's
            // centre behind it.
            let [bx, by] = [gx - cos * share * reach, gy - sin * share * reach];
            let [cx, cy] = [bx - cos * m.x + sin * m.y, by - sin * m.x - cos * m.y];
            let turn = Vector3::z() * heading;
            let robot = Isometry3::new(Vector3::new(cx, cy, -self.drop), turn);
            let spot = Pose::facing([cx, cy, 0.0], heading);
            reaches(&(robot * arm.mount)).then_some(spot)
        })
    }

    /// The state of the part that works now.
    fn part_state(&self) -> State {
        match self.part {
            Part::Base => self.base.state(),
            Part::Arm(_) if self.unplaced => State::Blocked,
            Part::Arm(_) => self.working().state(),
        }
    }

    /// Where the base of arm `k` is in the world, as far as the brain knows
    /// where the robot is. Robots on the ground stand level, and their body
    /// is `drop` lower than its height in the robot file.
    fn arm_base(&self, k: usize) -> Option<Isometry3<f64>> {
        let robot = self.base.pose()?;
        let [x, y, _] = robot.position;
        let turn = Vector3::z() * robot.yaw();
        Some(Isometry3::new(Vector3::new(x, y, -self.drop), turn) * self.arms[k].mount)
    }

    /// Which arm a pose's name is for, and the pose's own name: "left/up" is
    /// the pose "up" of the arm called "left". A name without the name of
    /// one of the arms in front is for the first.
    fn pose_of<'a>(&self, name: &'a str) -> (usize, &'a str) {
        if let Some((arm, pose)) = name.split_once('/')
            && let Some(k) = self.arms.iter().position(|a| a.name == arm)
        {
            return (k, pose);
        }
        (0, name)
    }

    /// Arm `k` is to work now: the base and the other arms stop, and the arm
    /// learns what is around it from where the robot stands, and where the
    /// other arms are. Returns where the arm's base is, if that is known.
    fn work(&mut self, k: usize) -> Option<Isometry3<f64>> {
        self.base.cancel();
        self.part = Part::Arm(k);
        self.halt = true;
        self.unplaced = false;
        if self.arms.len() > 1 {
            let from = self.arms[k].mount.inverse();
            let mut others: Vec<Outline> = Vec::new();
            for (j, arm) in self.arms.iter_mut().enumerate() {
                if j != k {
                    // One arm moves at a time.
                    arm.brain.cancel();
                    others.extend(arm.brain.outline(&(from * arm.mount)));
                }
            }
            self.arms[k].brain.keep_clear_of(others);
        }
        let base = self.arm_base(k)?;
        let arm = &mut self.arms[k];
        let moved = arm.told_at.is_none_or(|t| {
            let far = (t.translation.vector - base.translation.vector).norm();
            far > MOVED || t.rotation.angle_to(&base.rotation) > MOVED
        });
        if moved {
            // What the arm holds or moved, it keeps, unless the scene is new.
            let around: Vec<_> = self.obstacles.iter().map(|o| on_arm(&base, o)).collect();
            let new = std::mem::take(&mut arm.fresh);
            arm.brain.set_scene(&around, &base, new);
            arm.told_at = Some(base);
        }
        Some(base)
    }

    /// The arm that the last order was for, or the first.
    fn working(&self) -> &ArmBrain {
        match self.part {
            Part::Arm(k) => &self.arms[k].brain,
            Part::Base => &self.arms[0].brain,
        }
    }
}

/// Gives `brain`, the brain of `arm`, whose kinematics are `chain`, the pose
/// "stow" that every arm has: worked out from its joints, unless its robot
/// file gives it.
pub(crate) fn add_stow(brain: &mut ArmBrain, arm: &Arm, chain: &Chain) -> anyhow::Result<()> {
    if arm.pose(STOW_POSE).is_none() {
        let stow = crate::reach::stow(arm, chain);
        brain
            .add_pose(STOW_POSE, &stow)
            .map_err(anyhow::Error::msg)?;
    }
    Ok(())
}

/// `pose`, in the world, from the arm's base at `base`.
fn to_arm(base: &Isometry3<f64>, pose: &Pose) -> Pose {
    let at = base.inverse_transform_point(&Point3::from(pose.position));
    let orientation = if pose.has_orientation() {
        let [x, y, z, w] = pose.orientation;
        let turn = UnitQuaternion::from_quaternion(Quaternion::new(w, x, y, z));
        let c = (base.rotation.inverse() * turn).into_inner().coords;
        [c.x, c.y, c.z, c.w]
    } else {
        pose.orientation
    };
    Pose {
        position: at.coords.into(),
        orientation,
    }
}

/// `point`, from the arm's base at `base`, in the world.
fn to_world(base: &Isometry3<f64>, point: [f64; 3]) -> [f64; 3] {
    base.transform_point(&Point3::from(point)).coords.into()
}

/// An obstacle in the world, from the arm's base at `base`, which is level.
fn on_arm(base: &Isometry3<f64>, o: &Obstacle) -> Obstacle {
    let turn = base.rotation.euler_angles().2;
    let shape = match &o.shape {
        ObstacleShape::Mesh {
            vertices,
            triangles,
        } => {
            let (sin, cos) = (-turn as f32).sin_cos();
            let back = |[x, y, z]: [f32; 3]| [cos * x - sin * y, sin * x + cos * y, z];
            ObstacleShape::Mesh {
                vertices: vertices.iter().map(|v| back(*v)).collect(),
                triangles: triangles.clone(),
            }
        }
        shape => shape.clone(),
    };
    Obstacle {
        position: to_arm(base, &Pose::at(o.position)).position,
        yaw: o.yaw - turn,
        shape,
        loose: o.loose,
    }
}

impl Brain for Carrier {
    fn sense(&mut self, sensors: &Sensors, now: f64) {
        self.base.sense(sensors, now);
        for arm in &mut self.arms {
            arm.brain.sense(sensors, now);
        }
    }

    /// Drives there. The arms hold their pose, but those that fold to drive
    /// fold first.
    fn set_goal(&mut self, goal: Pose) {
        self.jobs.clear();
        let stows: Vec<Job> = self.stows().collect();
        self.jobs.extend(stows);
        self.jobs.push_back(Job::Drive(goal));
        self.next_job();
    }

    /// Moves the first arm's tool to `goal`, in the world, along a straight
    /// line, while the base stands still: after driving up to it, if the
    /// arm cannot reach it from where the robot stands.
    fn set_line(&mut self, goal: Pose) {
        self.reach(0, goal);
    }

    /// The same for the tool of arm number `arm`, the first being 0. An arm
    /// that the robot does not have does nothing.
    fn set_line_of(&mut self, arm: usize, goal: Pose) {
        if arm < self.arms.len() {
            self.reach(arm, goal);
        }
    }

    fn set_obstacles(&mut self, obstacles: &[Obstacle]) {
        self.base.set_obstacles(obstacles);
        self.obstacles = obstacles.to_vec();
        for arm in &mut self.arms {
            arm.told_at = None;
            arm.fresh = true;
        }
    }

    fn set_keep_out(&mut self, areas: &[[f64; 4]]) {
        self.base.set_keep_out(areas);
    }

    fn set_steep(&mut self, areas: &[[f64; 4]]) {
        self.base.set_steep(areas);
    }

    fn set_others(&mut self, others: &[[f64; 3]]) {
        self.base.set_others(others);
    }

    fn cancel(&mut self) {
        self.jobs.clear();
        self.base.cancel();
        for arm in &mut self.arms {
            arm.brain.cancel();
        }
        self.part = Part::Base;
        self.unplaced = false;
    }

    fn set_map(&mut self, map: GridMap) {
        self.base.set_map(map);
    }

    fn set_area(&mut self, area: [f64; 4]) {
        self.base.set_area(area);
    }

    fn same_scan(&mut self, now: f64) {
        self.base.same_scan(now);
    }

    fn find_position(&mut self) {
        self.base.find_position();
    }

    fn trust_odometry(&mut self) {
        self.base.trust_odometry();
    }

    /// Goals for the arms' tools are from where their bases are then.
    fn set_drop(&mut self, metres: f64) {
        self.drop = metres;
    }

    /// The first arm's tool.
    fn grip(&mut self, close: bool) {
        self.jobs.clear();
        self.work(0);
        self.arms[0].brain.grip(close);
    }

    /// The first arm's tool.
    fn use_tool(&mut self, name: ToolName) {
        self.jobs.clear();
        self.work(0);
        self.arms[0].brain.use_tool(name);
    }

    /// Joint angles need not know where the robot is. "left/up" is the pose
    /// "up" of the arm called "left"; other names are of the first arm.
    fn go_to_pose(&mut self, name: &str) -> Result<(), String> {
        let (k, pose) = self.pose_of(name);
        self.jobs.clear();
        self.work(k);
        self.arms[k].brain.go_to_pose(pose)
    }

    fn pose_joints(&self, name: &str) -> Result<JointState, String> {
        let (k, pose) = self.pose_of(name);
        self.arms[k].brain.pose_joints(pose)
    }

    fn add_pose(&mut self, name: &str, angles: &[f64]) -> Result<(), String> {
        let (k, pose) = self.pose_of(name);
        self.arms[k].brain.add_pose(pose, angles)
    }

    /// The first arm's tool.
    fn tool(&self) -> Option<Fitted> {
        self.arms[0].brain.tool()
    }

    /// For a goal in the world, from where the robot stands now: of the
    /// first arm.
    fn joints_for(&self, goal: &Pose) -> Result<JointState, String> {
        let base = self.arm_base(0).ok_or(UNPLACED)?;
        self.arms[0].brain.joints_for(&to_arm(&base, goal))
    }

    fn think(&mut self, now: f64) -> Option<Command> {
        if !self.jobs.is_empty() && self.part_state() == State::Reached {
            self.next_job();
        }
        let working = match self.part {
            Part::Base => None,
            Part::Arm(k) => Some(k),
        };
        if working.is_some() && std::mem::take(&mut self.halt) {
            return Some(Command::Velocity(Twist::default()));
        }
        // A motion of an arm that was cut short stops first.
        for (j, arm) in self.arms.iter_mut().enumerate() {
            if Some(j) != working
                && let Some(stop) = arm.brain.think(now)
            {
                return Some(stop);
            }
        }
        match working {
            Some(k) => self.arms[k].brain.think(now),
            None => self.base.think(now),
        }
    }

    /// Between the jobs of one order, it is still on its way.
    fn state(&self) -> State {
        match self.part_state() {
            State::Reached if !self.jobs.is_empty() => State::Moving,
            state => state,
        }
    }

    fn reason(&self) -> Option<&str> {
        match self.part {
            Part::Base => self.base.reason(),
            Part::Arm(_) if self.unplaced => Some(UNPLACED),
            Part::Arm(_) => self.working().reason(),
        }
    }

    /// The way of the base, or of the working arm's tool, in the world.
    fn path(&self) -> Vec<[f64; 3]> {
        let arm = match self.part {
            Part::Arm(k) => self.arm_base(k).map(|base| (k, base)),
            Part::Base => None,
        };
        match arm {
            Some((k, base)) => {
                let tool = self.arms[k].brain.path().into_iter();
                tool.map(|p| to_world(&base, p)).collect()
            }
            None => self.base.path(),
        }
    }

    fn map(&self) -> Option<&GridMap> {
        self.base.map()
    }

    fn pose(&self) -> Option<Pose> {
        self.base.pose()
    }

    fn show_workings(&mut self, on: bool) {
        self.base.show_workings(on);
    }

    fn workings(&self) -> Option<&Workings> {
        self.base.workings()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    #[test]
    fn goals_in_the_world_are_turned_into_the_arms_frame() {
        // The robot at (1, 2) faces +y; the arm sits 0.2 m ahead of its
        // centre, 0.3 m up, turned to face backwards.
        let robot = Isometry3::new(Vector3::new(1.0, 2.0, 0.0), Vector3::z() * FRAC_PI_2);
        let mount = Isometry3::new(Vector3::new(0.2, 0.0, 0.3), Vector3::z() * PI);
        let base = robot * mount;
        // 0.5 m further ahead than the arm's base, and 0.1 m higher: behind
        // the arm, as it faces backwards.
        let goal = Pose::at([1.0, 2.7, 0.4]);
        let local = to_arm(&base, &goal);
        let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 1e-9);
        assert!(near(local.position, [-0.5, 0.0, 0.1]), "{local:?}");
        // Without an orientation, it stays without one.
        assert!(!local.has_orientation());
        assert!(near(to_world(&base, local.position), goal.position));
        // A tool that points along +y in the world points along -x for the
        // arm.
        let along_y = Pose::facing(goal.position, FRAC_PI_2);
        let turned = to_arm(&base, &along_y);
        assert!((turned.yaw().abs() - PI).abs() < 1e-9, "{}", turned.yaw());
        // Obstacles turn with it.
        let crate_ = Obstacle {
            position: [1.0, 3.0, 0.2],
            yaw: 0.0,
            shape: ObstacleShape::Box([0.4, 0.4, 0.4]),
            loose: true,
        };
        let seen = on_arm(&base, &crate_);
        assert!(near(seen.position, [-0.8, 0.0, -0.1]), "{seen:?}");
        let off = seen.yaw - FRAC_PI_2;
        assert!(off.sin().abs() < 1e-9 && off.cos() > 0.0, "{}", seen.yaw);
        assert!(seen.loose);
    }
}
