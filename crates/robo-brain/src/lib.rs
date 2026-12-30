//! Decides what the robot does. This crate knows nothing about the simulator:
//! it gets sensor messages and returns commands, so the same code runs against
//! the simulation and on the real robot.

mod arm;
mod carrier;
mod collision;
mod grid;
pub mod kinematics;
mod localize;
mod maps;
mod navigator;
mod particles;
mod paths;
mod planner;
pub mod reach;
mod workings;

pub use grid::{CELL, GridMap, MOST_CELLS, NoWay};
pub use maps::Found;
pub use workings::Workings;

use std::sync::Arc;

use robo_msgs::{
    Command, Fitted, JointState, Obstacle, Pose, RobotConfig, RobotKind, Sensors, ToolName,
};

/// Without fresh sensor data for this long, the robot is told to stop.
pub const SENSOR_TIMEOUT: f64 = 0.5;
/// Why a robot without an arm cannot go to an arm's pose.
pub const NO_ARM: &str = "This robot has no arm.";

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum State {
    Idle,
    Moving,
    Reached,
    /// There is no safe way to the goal at the moment.
    Blocked,
    /// No fresh sensor data.
    #[default]
    NoSensors,
    /// Looking for its own position on the map.
    Locating,
}

pub trait Brain: Send + Sync {
    /// `now` is the brain's own clock; it is never compared to message stamps.
    fn sense(&mut self, sensors: &Sensors, now: f64);
    /// For wheeled robots and drones a point on the map, for arms a tool pose.
    fn set_goal(&mut self, goal: Pose);
    /// Like `set_goal`, but an arm's tool goes along a straight line.
    fn set_line(&mut self, goal: Pose) {
        self.set_goal(goal);
    }
    /// Like `set_line`, for the robot's arm number `arm`: 0 for its first,
    /// or one of the others that a robot carries. A brain with one arm
    /// moves only that one.
    fn set_line_of(&mut self, arm: usize, goal: Pose) {
        if arm == 0 {
            self.set_line(goal);
        }
    }
    /// Fixed objects around the robot. Arms keep clear of them, and so do
    /// robots without a laser scanner. For arms, relative to the arm's base.
    fn set_obstacles(&mut self, obstacles: &[Obstacle]);
    /// Areas to keep out of, though nothing is there: x and y of the centre,
    /// the length along x, and the width along y.
    fn set_keep_out(&mut self, _areas: &[[f64; 4]]) {}
    /// Ground too steep for the robot, as `set_keep_out` takes areas. Kept
    /// out of the same way, though a goal there is refused with its own
    /// reason.
    fn set_steep(&mut self, _areas: &[[f64; 4]]) {}
    /// Other robots around it, which move: x and y of each on the map, and
    /// how far around that it takes room, in metres. Paths keep clear of
    /// them, as of people. A simulation with several robots tells each one
    /// now and then; until then there are none.
    fn set_others(&mut self, _others: &[[f64; 3]]) {}
    /// Where the robot can go, such as a simulated scene's floor, in the
    /// frame of its odometry: x and y of the middle, the length along x, and
    /// the width along y. The maps that it draws itself then cover it, up to
    /// `MOST_CELLS` cells a side; without, they reach 40 m around its start.
    fn set_area(&mut self, _area: [f64; 4]) {}
    /// The laser scans that came with the last `sense` were those of before,
    /// sent again, and left out: the robot and what it sees stood still. Its
    /// map need not take them in again, but its scanner still works.
    fn same_scan(&mut self, _now: f64) {}
    fn cancel(&mut self);
    /// Starts from a map, such as one that was saved before. Positions are
    /// then on that map.
    fn set_map(&mut self, _map: GridMap) {}
    /// Finds out by itself where on the map it stands, instead of trusting
    /// where it was put.
    fn find_position(&mut self) {}
    /// Trusts odometry alone, and does not correct it with what the laser
    /// scanner sees.
    fn trust_odometry(&mut self) {}
    /// How far the robot's body is now below where it is when it stands, in
    /// metres, such as while a walking robot sits. An arm that it carries is
    /// that much lower too. 0 until told.
    fn set_drop(&mut self, _metres: f64) {}
    /// Closes the gripper if true, opens it if false, once it stands still.
    fn grip(&mut self, _close: bool) {}
    /// Fits an arm with another of the tools in its robot file, once it
    /// stands still.
    fn use_tool(&mut self, _name: ToolName) {}
    /// Moves an arm to its pose with this name, once it stands still:
    /// "home", or one of the arm's `poses`. Says why it cannot, such as for
    /// a name that the arm does not know.
    fn go_to_pose(&mut self, _name: &str) -> Result<(), String> {
        Err(NO_ARM.into())
    }
    /// The joint angles of an arm's pose with this name, for an arm whose
    /// motion something else plans, such as MoveIt.
    fn pose_joints(&self, _name: &str) -> Result<JointState, String> {
        Err(NO_ARM.into())
    }
    /// Gives an arm the pose `name`, at joint angles `angles`, or puts it in
    /// the place of the pose with that name, such as one just saved in the
    /// robot's file. Says why it cannot.
    fn add_pose(&mut self, _name: &str, _angles: &[f64]) -> Result<(), String> {
        Err(NO_ARM.into())
    }
    /// The tool fitted to an arm now, and whether it is on.
    fn tool(&self) -> Option<Fitted> {
        None
    }
    /// For an arm whose motion something else plans, such as MoveIt: the
    /// joint values that bring the tool to `goal`, near those of now, where
    /// nothing that the brain knows of is in the way.
    fn joints_for(&self, _goal: &Pose) -> Result<JointState, String> {
        Err("Only an arm has joints to move.".into())
    }
    /// Call this about 20 times per second and send the result to the robot.
    fn think(&mut self, now: f64) -> Option<Command>;
    fn state(&self) -> State;
    /// Why the state is `Blocked`, if more is known.
    fn reason(&self) -> Option<&str> {
        None
    }
    /// The planned path, for display.
    fn path(&self) -> Vec<[f64; 3]>;
    fn map(&self) -> Option<&GridMap> {
        None
    }
    /// Where the robot is on the map. Better than its own `odom`, which drifts.
    fn pose(&self) -> Option<Pose> {
        None
    }
    /// Keeps what the methods of navigation try, for `workings`, while `on`.
    /// Off at first, as it costs time.
    fn show_workings(&mut self, _on: bool) {}
    /// What the methods of navigation tried last, once `show_workings` asked
    /// for it: particles, searched cells, trees and imagined ways.
    fn workings(&self) -> Option<&Workings> {
        None
    }
}

/// What a brain thinks at one moment, to show it while the brain works on.
#[derive(Clone, Default)]
pub struct View {
    pub state: State,
    /// Why the state is `Blocked`, if more is known.
    pub reason: Option<String>,
    pub path: Vec<[f64; 3]>,
    /// The walls on the map.
    pub map: Arc<Vec<[f64; 2]>>,
    /// Where the robot is on the map.
    pub pose: Option<Pose>,
    /// An arm's tool, and whether it is on.
    pub tool: Option<Fitted>,
    /// What the methods of navigation tried, if `Brain::show_workings` asked.
    pub workings: Option<Workings>,
    /// The version of the brain's map that `map` was made from by
    /// `update_map`, None for no map, if it was.
    map_from: Option<Option<u64>>,
}

impl View {
    /// `map` comes from `map_of`, and only when the map has changed.
    pub fn update(&mut self, brain: &dyn Brain, map: Option<Arc<Vec<[f64; 2]>>>) {
        self.state = brain.state();
        self.reason = brain.reason().map(str::to_owned);
        self.path = brain.path();
        self.pose = brain.pose();
        self.tool = brain.tool();
        copy_workings(&mut self.workings, brain.workings());
        if let Some(map) = map {
            self.map = map;
            self.map_from = None;
        }
    }

    /// Takes the walls of the brain's map again, but only if they changed
    /// since the last time: otherwise `map` stays the very same, so that
    /// what is drawn of it need not be drawn again.
    pub fn update_map(&mut self, brain: &dyn Brain) {
        let version = brain.map().map(GridMap::version);
        if self.map_from != Some(version) {
            self.map = Self::map_of(brain);
            self.map_from = Some(version);
        }
    }

    pub fn map_of(brain: &dyn Brain) -> Arc<Vec<[f64; 2]>> {
        Arc::new(brain.map().map_or(Vec::new(), |m| m.occupied().collect()))
    }
}

/// Copies what the methods of navigation tried into `to`, in the room that it
/// has already, as this is done again and again.
fn copy_workings(to: &mut Option<Workings>, from: Option<&Workings>) {
    match (to, from) {
        (Some(to), Some(from)) => {
            let Workings {
                particles,
                expanded,
                tree,
                trajectories,
                chosen,
            } = from;
            to.particles.clone_from(particles);
            to.expanded.clone_from(expanded);
            to.tree.clone_from(tree);
            to.trajectories.clone_from(trajectories);
            to.chosen = *chosen;
        }
        (to, from) => *to = from.cloned(),
    }
}

pub fn make_brain(cfg: &RobotConfig) -> anyhow::Result<Box<dyn Brain>> {
    let nav = cfg.navigation;
    let base = match &cfg.kind {
        RobotKind::Mobile(m) => navigator::Navigator::for_mobile(m).with(nav),
        RobotKind::Drone(d) => navigator::Navigator::for_drone(d).with(nav),
        RobotKind::Legged(l) => navigator::Navigator::for_legged(l).with(nav),
        RobotKind::Arm(a) => {
            let mut brain = arm::ArmBrain::new(a)?.with(nav.arm_planner);
            carrier::add_stow(&mut brain, a, &kinematics::Chain::of(a)?)?;
            return Ok(Box::new(brain));
        }
    };
    // A robot that carries arms drives as the others, and moves each arm as
    // an arm robot does, around the robot's own body and its other arms.
    if cfg.carried_arm().is_none() {
        return Ok(Box::new(base));
    }
    let arms: Vec<_> = cfg.all_arms().collect();
    let carrier = carrier::Carrier::new(base, &arms, nav.arm_planner, body(cfg))?;
    Ok(Box::new(carrier))
}

/// The space that a robot on the ground takes up: its length, its width and
/// how high its top is, as its navigator has them. Zero for others.
fn body(cfg: &RobotConfig) -> [f64; 3] {
    match &cfg.kind {
        RobotKind::Mobile(m) => [m.size[0], m.size[1], m.size[2] + 0.4 * m.wheel_radius],
        RobotKind::Legged(l) => l.size,
        RobotKind::Drone(_) | RobotKind::Arm(_) => [0.0; 3],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What the methods tried is copied whole, into room kept or not.
    #[test]
    fn workings_are_copied_whole() {
        let first = Workings {
            particles: vec![[1.0, 2.0, 0.5, 1.0]],
            expanded: vec![[2.0, 1.0]; 3],
            tree: vec![[[0.5, 0.5], [1.0, 0.5]]],
            trajectories: vec![vec![[1.0, 2.0]; 2]; 2],
            chosen: Some(1),
        };
        let mut to = None;
        copy_workings(&mut to, Some(&first));
        assert_eq!(to.as_ref(), Some(&first));
        let mut second = first.clone();
        second.expanded.clear();
        second.trajectories.truncate(1);
        second.chosen = None;
        copy_workings(&mut to, Some(&second));
        assert_eq!(to.as_ref(), Some(&second));
        copy_workings(&mut to, None);
        assert_eq!(to, None);
    }
}
