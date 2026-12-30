//! Robots that carry an arm, such as a robot dog with an arm on its back:
//! the base drives as any other robot's does, and the arm moves its tool as
//! an arm robot's does, while the base stands still.

use crate::arm::ArmBrain;
use crate::navigator::Navigator;
use crate::{Brain, GridMap, State, Workings};
use nalgebra::{Isometry3, Point3, Quaternion, UnitQuaternion, Vector3};
use robo_msgs::{
    Arm, ArmPlanner, Command, Fitted, JointState, Obstacle, ObstacleShape, Pose, Sensors, ToolName,
    Twist,
};

/// Why the arm does not move, while the brain does not know where the robot
/// is, and so where the arm is.
const UNPLACED: &str = "Where the robot is, is not known yet.";
/// The robot moved more than this, in metres or radians, since the arm was
/// last told what is around it.
const MOVED: f64 = 0.01;

/// Which part of the robot the last order was for.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Part {
    Base,
    Arm,
}

pub struct Carrier {
    base: Navigator,
    arm: ArmBrain,
    /// Where the arm's base sits on the robot: from the floor below the
    /// robot's centre, x ahead, y left, z up.
    mount: Isometry3<f64>,
    /// How far the robot's body, and the arm with it, is below where it is
    /// when the robot stands, such as while it sits.
    drop: f64,
    part: Part,
    /// The base is to be stopped, before the arm moves.
    halt: bool,
    /// The arm cannot move, as it is not known where the robot is.
    unplaced: bool,
    /// What the robot knows of the scene, in the world, and where the arm's
    /// base was when the arm was told of it last.
    obstacles: Vec<Obstacle>,
    told_at: Option<Isometry3<f64>>,
    /// The arm has not been told of `obstacles` yet.
    fresh: bool,
}

impl Carrier {
    /// `base` drives the robot; `arm` is the arm that it carries.
    pub fn new(base: Navigator, arm: &Arm, planner: ArmPlanner) -> anyhow::Result<Self> {
        let [x, y, z] = arm.mount;
        let turn = Vector3::z() * arm.mount_yaw.to_radians();
        Ok(Self {
            base,
            arm: ArmBrain::new(arm)?.with(planner),
            mount: Isometry3::new(Vector3::new(x, y, z), turn),
            drop: 0.0,
            part: Part::Base,
            halt: false,
            unplaced: false,
            obstacles: Vec::new(),
            told_at: None,
            fresh: false,
        })
    }

    /// Where the arm's base is in the world, as far as the brain knows where
    /// the robot is. Robots on the ground stand level, and their body is
    /// `drop` lower than its height in the robot file.
    fn arm_base(&self) -> Option<Isometry3<f64>> {
        let robot = self.base.pose()?;
        let [x, y, _] = robot.position;
        let turn = Vector3::z() * robot.yaw();
        Some(Isometry3::new(Vector3::new(x, y, -self.drop), turn) * self.mount)
    }

    /// The arm is to work now: the base stops, and the arm learns what is
    /// around it from where the robot stands. Returns where the arm's base
    /// is, if that is known.
    fn work(&mut self) -> Option<Isometry3<f64>> {
        self.base.cancel();
        self.part = Part::Arm;
        self.halt = true;
        self.unplaced = false;
        let base = self.arm_base()?;
        let moved = self.told_at.is_none_or(|t| {
            let far = (t.translation.vector - base.translation.vector).norm();
            far > MOVED || t.rotation.angle_to(&base.rotation) > MOVED
        });
        if moved {
            // What the arm holds or moved, it keeps, unless the scene is new.
            let around: Vec<_> = self.obstacles.iter().map(|o| on_arm(&base, o)).collect();
            let new = std::mem::take(&mut self.fresh);
            self.arm.set_scene(&around, &base, new);
            self.told_at = Some(base);
        }
        Some(base)
    }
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
        self.arm.sense(sensors, now);
    }

    /// Drives there. The arm holds its pose.
    fn set_goal(&mut self, goal: Pose) {
        self.arm.cancel();
        self.part = Part::Base;
        self.base.set_goal(goal);
    }

    /// Moves the arm's tool to `goal`, in the world, along a straight line,
    /// while the base stands still.
    fn set_line(&mut self, goal: Pose) {
        match self.work() {
            Some(base) => self.arm.set_line(to_arm(&base, &goal)),
            None => self.unplaced = true,
        }
    }

    fn set_obstacles(&mut self, obstacles: &[Obstacle]) {
        self.base.set_obstacles(obstacles);
        self.obstacles = obstacles.to_vec();
        self.told_at = None;
        self.fresh = true;
    }

    fn set_keep_out(&mut self, areas: &[[f64; 4]]) {
        self.base.set_keep_out(areas);
    }

    fn set_others(&mut self, others: &[[f64; 3]]) {
        self.base.set_others(others);
    }

    fn cancel(&mut self) {
        self.base.cancel();
        self.arm.cancel();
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

    /// Goals for the arm's tool are from where its base is then.
    fn set_drop(&mut self, metres: f64) {
        self.drop = metres;
    }

    fn grip(&mut self, close: bool) {
        self.work();
        self.arm.grip(close);
    }

    fn use_tool(&mut self, name: ToolName) {
        self.work();
        self.arm.use_tool(name);
    }

    /// Joint angles need not know where the robot is.
    fn go_to_pose(&mut self, name: &str) -> Result<(), String> {
        self.work();
        self.arm.go_to_pose(name)
    }

    fn pose_joints(&self, name: &str) -> Result<JointState, String> {
        self.arm.pose_joints(name)
    }

    fn add_pose(&mut self, name: &str, angles: &[f64]) -> Result<(), String> {
        self.arm.add_pose(name, angles)
    }

    fn tool(&self) -> Option<Fitted> {
        self.arm.tool()
    }

    /// For a goal in the world, from where the robot stands now.
    fn joints_for(&self, goal: &Pose) -> Result<JointState, String> {
        let base = self.arm_base().ok_or(UNPLACED)?;
        self.arm.joints_for(&to_arm(&base, goal))
    }

    fn think(&mut self, now: f64) -> Option<Command> {
        match self.part {
            Part::Base => {
                // A motion of the arm that was cut short stops first.
                if let Some(stop) = self.arm.think(now) {
                    return Some(stop);
                }
                self.base.think(now)
            }
            Part::Arm => {
                if std::mem::take(&mut self.halt) {
                    return Some(Command::Velocity(Twist::default()));
                }
                self.arm.think(now)
            }
        }
    }

    fn state(&self) -> State {
        match self.part {
            Part::Base => self.base.state(),
            Part::Arm if self.unplaced => State::Blocked,
            Part::Arm => self.arm.state(),
        }
    }

    fn reason(&self) -> Option<&str> {
        match self.part {
            Part::Base => self.base.reason(),
            Part::Arm if self.unplaced => Some(UNPLACED),
            Part::Arm => self.arm.reason(),
        }
    }

    /// The way of the base, or of the arm's tool, in the world.
    fn path(&self) -> Vec<[f64; 3]> {
        match self.arm_base().filter(|_| self.part == Part::Arm) {
            Some(base) => {
                let tool = self.arm.path().into_iter();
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
