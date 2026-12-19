//! MoveIt's `MoveGroup` action, as far as this app uses it: goals in joint
//! values, which MoveIt plans a way to and carries out. The layout is the one
//! of moveit_msgs 2.2 to 2.7.1, as in ROS 2 Humble, Jazzy and Kilted.

use crate::{Header, JointState, Pose, Transform, Twist};
use serde::{Deserialize, Serialize};

/// A sequence that this app always leaves empty. Empty, any sequence is
/// the same on the wire.
type Unused = Vec<()>;

/// A goal for `MoveGroup`, as `_action/send_goal` takes it: with its id in
/// front.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MoveGroupGoal {
    pub goal_id: [u8; 16],
    pub request: MotionPlanRequest,
    pub planning_options: PlanningOptions,
}

/// The pipeline and planner of MoveIt that move the tool along a straight
/// line.
pub const LINE_PIPELINE: &str = "pilz_industrial_motion_planner";
pub const LINE_PLANNER: &str = "LIN";

impl MoveGroupGoal {
    /// To bring the joints of `group` to `joints`, at `speed`, a fraction of
    /// their speed limits. `straight` moves the tool along a straight line,
    /// with the Pilz planner.
    pub fn to_joints(
        goal_id: [u8; 16],
        group: &str,
        joints: &JointState,
        speed: f64,
        straight: bool,
    ) -> Self {
        let joint_constraints = (joints.name.iter().zip(&joints.position))
            .map(|(name, &position)| JointConstraint {
                joint_name: name.clone(),
                position,
                tolerance_above: 1e-4,
                tolerance_below: 1e-4,
                weight: 1.0,
            })
            .collect();
        let (pipeline_id, planner_id) = match straight {
            true => (LINE_PIPELINE.into(), LINE_PLANNER.into()),
            // MoveIt's own choice.
            false => (String::new(), String::new()),
        };
        // `is_diff` without anything else: from where the arm is now, in
        // the scene that MoveIt knows.
        let now = RobotState {
            is_diff: true,
            ..Default::default()
        };
        Self {
            goal_id,
            request: MotionPlanRequest {
                start_state: now.clone(),
                goal_constraints: vec![Constraints {
                    joint_constraints,
                    ..Default::default()
                }],
                pipeline_id,
                planner_id,
                group_name: group.into(),
                num_planning_attempts: 1,
                allowed_planning_time: 5.0,
                max_velocity_scaling_factor: speed,
                max_acceleration_scaling_factor: speed,
                ..Default::default()
            },
            planning_options: PlanningOptions {
                planning_scene_diff: PlanningScene {
                    robot_state: now,
                    is_diff: true,
                    ..Default::default()
                },
                ..Default::default()
            },
        }
    }
}

/// `moveit_msgs/MotionPlanRequest`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MotionPlanRequest {
    pub workspace_parameters: WorkspaceParameters,
    pub start_state: RobotState,
    pub goal_constraints: Vec<Constraints>,
    pub path_constraints: Constraints,
    /// `TrajectoryConstraints`, whose only field is a sequence.
    pub trajectory_constraints: Unused,
    pub reference_trajectories: Unused,
    pub pipeline_id: String,
    pub planner_id: String,
    pub group_name: String,
    pub num_planning_attempts: i32,
    pub allowed_planning_time: f64,
    pub max_velocity_scaling_factor: f64,
    pub max_acceleration_scaling_factor: f64,
    /// Named `cartesian_speed_end_effector_link` in Humble.
    pub cartesian_speed_limited_link: String,
    pub max_cartesian_speed: f64,
}

/// `moveit_msgs/WorkspaceParameters`. All zero: MoveIt's own.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct WorkspaceParameters {
    pub header: Header,
    pub min_corner: [f64; 3],
    pub max_corner: [f64; 3],
}

/// `moveit_msgs/RobotState`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RobotState {
    pub joint_state: JointState,
    pub multi_dof_joint_state: MultiDofJointState,
    pub attached_collision_objects: Unused,
    pub is_diff: bool,
}

/// `sensor_msgs/MultiDOFJointState`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MultiDofJointState {
    pub header: Header,
    pub joint_names: Vec<String>,
    pub transforms: Vec<Transform>,
    pub twist: Vec<Twist>,
    pub wrench: Unused,
}

/// `moveit_msgs/Constraints`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Constraints {
    pub name: String,
    pub joint_constraints: Vec<JointConstraint>,
    pub position_constraints: Unused,
    pub orientation_constraints: Unused,
    pub visibility_constraints: Unused,
}

/// `moveit_msgs/JointConstraint`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct JointConstraint {
    pub joint_name: String,
    pub position: f64,
    pub tolerance_above: f64,
    pub tolerance_below: f64,
    pub weight: f64,
}

/// `moveit_msgs/PlanningOptions`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PlanningOptions {
    pub planning_scene_diff: PlanningScene,
    pub plan_only: bool,
    pub look_around: bool,
    pub look_around_attempts: i32,
    pub max_safe_execution_cost: f64,
    pub replan: bool,
    pub replan_attempts: i32,
    pub replan_delay: f64,
}

/// `moveit_msgs/PlanningScene`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PlanningScene {
    pub name: String,
    pub robot_state: RobotState,
    pub robot_model_name: String,
    pub fixed_frame_transforms: Unused,
    /// `AllowedCollisionMatrix`: four sequences.
    pub allowed_collision_matrix: [Unused; 4],
    pub link_padding: Unused,
    pub link_scale: Unused,
    pub object_colors: Unused,
    pub world: PlanningSceneWorld,
    pub is_diff: bool,
}

/// `moveit_msgs/PlanningSceneWorld`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PlanningSceneWorld {
    pub collision_objects: Unused,
    pub octomap: OctomapWithPose,
}

/// `octomap_msgs/OctomapWithPose`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct OctomapWithPose {
    pub header: Header,
    pub origin: Pose,
    pub octomap: Octomap,
}

/// `octomap_msgs/Octomap`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Octomap {
    pub header: Header,
    pub binary: bool,
    pub id: String,
    pub resolution: f64,
    pub data: Vec<i8>,
}

/// The start of what `_action/get_result` answers: the goal's status, and
/// the start of `MoveGroup`'s result, its `MoveItErrorCodes`. The rest is
/// not read.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MoveGroupResult {
    pub status: i8,
    pub error_code: i32,
}

/// What MoveIt's error code means, for the user.
pub fn error_text(code: i32) -> String {
    let text = match code {
        -1 => "MoveIt found no way there",
        -2 => "MoveIt's plan was not valid",
        -3 => "Something came in the way while the arm moved",
        -4 => "The arm's controller did not carry out the motion",
        -6 => "MoveIt ran out of time",
        -7 => "Another goal took its place",
        -10 => "MoveIt sees the arm touching something already",
        -12 => "MoveIt sees something in the way at the goal",
        -15 => "MoveIt has no planning group of that name. Choose the right one",
        -16 | -27 => "MoveIt cannot take this goal",
        -18 => "MoveIt does not know the arm's links. Is it the same robot?",
        -21 => "MoveIt could not work out where things are (tf)",
        -31 => "MoveIt found no joint values for this goal",
        code => return format!("MoveIt gave up on the goal (error {code})."),
    };
    format!("{text}.")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::encode;

    #[test]
    fn a_goal_has_the_layout_of_moveit() -> anyhow::Result<()> {
        let joints = JointState {
            name: vec!["j1".into()],
            position: vec![0.5],
            ..Default::default()
        };
        let goal = MoveGroupGoal::to_joints([7; 16], "arm", &joints, 0.25, false);
        let bytes = encode(&goal)?;
        // Counted field by field, with CDR's alignment, after the 4 bytes
        // of the CDR header.
        let at = |offset: usize| 4 + offset;
        assert_eq!(bytes.len(), at(592));
        assert_eq!(bytes[at(0)..at(16)], [7; 16]);
        // The joint's name, and its position.
        assert_eq!(bytes[at(168)..at(175)], *b"\x03\0\0\0j1\0");
        assert_eq!(bytes[at(176)..at(184)], 0.5f64.to_le_bytes());
        assert_eq!(bytes[at(268)..at(276)], *b"\x04\0\0\0arm\0");
        assert_eq!(bytes[at(296)..at(304)], 0.25f64.to_le_bytes());
        // The planning scene's `is_diff`, and the last field.
        assert_eq!(bytes[at(556)], 1);
        assert_eq!(bytes[at(584)..at(592)], 0f64.to_le_bytes());
        let line = MoveGroupGoal::to_joints([7; 16], "arm", &joints, 0.25, true);
        assert_eq!(line.request.planner_id, LINE_PLANNER);
        Ok(())
    }

    #[test]
    fn only_the_start_of_a_result_is_read() -> anyhow::Result<()> {
        let mut bytes = encode(&MoveGroupResult {
            status: 6,
            error_code: -12,
        })?;
        // The rest of a real result follows.
        bytes.extend([0; 40]);
        let result: MoveGroupResult = crate::decode(&bytes)?;
        assert_eq!((result.status, result.error_code), (6, -12));
        assert!(error_text(-12).contains("in the way"));
        Ok(())
    }
}
