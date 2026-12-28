//! The arm part of a robot over ROS 2: an arm robot's, or the arm that a
//! wheeled or walking robot carries. Its joints come on `joint_states`, its
//! moves go on `joint_trajectory`, and its gripper is told on `gripper` or
//! by a GripperCommand action.

use crate::ros::{Latest, Link, grip_action, grip_trajectory};
use anyhow::Context;
use robo_brain::kinematics::Chain;
use robo_msgs::{Arm, Command, JointState, RobotConfig, Tool, ToolOutput};

pub(crate) struct ArmPart {
    joints: Latest<JointState>,
    /// The joints to keep, by name: others in the same message, such as a
    /// walking robot's legs, are left out. Empty: all of them.
    names: Vec<String>,
    /// Why the arm's joints are not used: the robot sends other joints only.
    stray: Option<String>,
    joint_states: String,
    trajectory: String,
    gripper: String,
    /// The arm's tools, and which one is fitted.
    tools: Vec<Tool>,
    fitted: usize,
}

impl ArmPart {
    /// Listens to the joints. For an arm that a wheeled or walking robot
    /// carries, only its own joints are kept, as its URDF names them.
    pub fn listen(link: &Link, cfg: &RobotConfig) -> anyhow::Result<Self> {
        let topics = &cfg.topics;
        let names = match cfg.carried_arm() {
            Some(arm) => names_of(arm)?,
            None => Vec::new(),
        };
        let (tools, fitted) = match cfg.arm() {
            Some(a) => (a.tools(), a.start_index()),
            None => (Vec::new(), 0),
        };
        Ok(Self {
            joints: link.latest(&topics.joint_states)?,
            names,
            stray: None,
            joint_states: topics.joint_states.trim().to_owned(),
            trajectory: topics.joint_trajectory.clone(),
            gripper: topics.gripper.clone(),
            tools,
            fitted,
        })
    }

    /// The arm's newest joint states, if they came since the last call.
    pub fn joints(&mut self) -> Option<JointState> {
        let msg = self.joints.take()?;
        match only(msg, &self.names) {
            Ok(kept) => {
                self.stray = None;
                Some(kept)
            }
            Err(all) => {
                if self.stray.is_none() {
                    self.stray = Some(stray(&self.joint_states, &all));
                }
                None
            }
        }
    }

    /// What the user should know, such as that the arm's joints do not come.
    pub fn status(&self) -> Option<String> {
        self.stray.clone()
    }

    /// Sends a command for the arm: a move, or one for its tool. Velocities
    /// are for the robot's base.
    pub fn send(&mut self, link: &Link, cmd: &Command) -> anyhow::Result<()> {
        match cmd {
            Command::Trajectory(t) => link.publish(&self.trajectory, t, true),
            Command::Gripper(on) => {
                let tool = self.tools.get(self.fitted);
                let tool = tool.context("this robot has no tools")?;
                match (&tool.output, &tool.fingers) {
                    (Some(ToolOutput::RosGripper { action, .. }), _) => {
                        grip_action(link, action, tool, *on)
                    }
                    // As ros2_control's joint trajectory controllers take it.
                    (None, Some(g)) => {
                        let msg = grip_trajectory(g, *on);
                        link.publish(&self.gripper, &msg, true)
                    }
                    _ => Err(crate::cannot_switch(tool)),
                }
            }
            Command::UseTool(name) => {
                let tools = &self.tools;
                self.fitted = (tools.iter().position(|t| t.name == name.as_str()))
                    .with_context(|| format!("the robot file has no tool '{name}'"))?;
                Ok(())
            }
            Command::Velocity(_) => anyhow::bail!("an arm only understands trajectories"),
        }
    }
}

/// The names of an arm's joints, from its URDF, and of its tools' fingers.
pub(crate) fn names_of(arm: &Arm) -> anyhow::Result<Vec<String>> {
    let chain = Chain::load(&arm.urdf, &arm.tool_link)?;
    let mut names: Vec<String> = chain.limits.into_iter().map(|l| l.name).collect();
    for tool in arm.tools() {
        if let Some(g) = tool.fingers {
            names.extend(g.joints);
        }
    }
    names.dedup();
    Ok(names)
}

/// The joints of `msg` that are named in `names`, in the order of `msg`.
/// Empty `names` keeps them all. If none of them is there, the names that
/// `msg` has instead.
fn only(msg: JointState, names: &[String]) -> Result<JointState, Vec<String>> {
    if names.is_empty() {
        return Ok(msg);
    }
    let keep: Vec<usize> = (0..msg.name.len())
        .filter(|&i| names.contains(&msg.name[i]))
        .collect();
    if keep.is_empty() {
        return Err(msg.name);
    }
    let count = msg.name.len();
    // ROS leaves out the values that a robot does not measure.
    let pick = |values: &[f64]| -> Vec<f64> {
        if values.len() != count {
            return Vec::new();
        }
        keep.iter().map(|&i| values[i]).collect()
    };
    Ok(JointState {
        name: keep.iter().map(|&i| msg.name[i].clone()).collect(),
        position: pick(&msg.position),
        velocity: pick(&msg.velocity),
        effort: pick(&msg.effort),
        header: msg.header,
    })
}

/// Why the joints on `topic` are not used, with some of the names that came.
fn stray(topic: &str, all: &[String]) -> String {
    let shown: Vec<&str> = all.iter().take(6).map(String::as_str).collect();
    let more = if all.len() > shown.len() { ", …" } else { "" };
    format!(
        "'{topic}' has none of the arm's joints, only {}{more}. Choose the arm's joint states \
         under Topics, or check the joint names in the arm's URDF.",
        shown.join(", ")
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn names(all: &[&str]) -> Vec<String> {
        all.iter().map(|n| (*n).to_owned()).collect()
    }

    #[test]
    fn keeps_the_arms_joints_and_leaves_out_the_legs() {
        let msg = JointState {
            name: names(&["FL_hip", "joint1", "FR_hip", "joint2"]),
            position: vec![0.1, 0.2, 0.3, 0.4],
            velocity: vec![1.0, 2.0, 3.0, 4.0],
            ..Default::default()
        };
        let arm = names(&["joint1", "joint2", "joint3"]);
        let kept = only(msg.clone(), &arm).unwrap();
        assert_eq!(kept.name, ["joint1", "joint2"]);
        assert_eq!(kept.position, [0.2, 0.4]);
        assert_eq!(kept.velocity, [2.0, 4.0]);
        // Not measured.
        assert!(kept.effort.is_empty());
        // An arm robot keeps everything.
        assert_eq!(only(msg.clone(), &[]).unwrap(), msg);
    }

    #[test]
    fn says_which_joints_came_instead() {
        let msg = JointState {
            name: names(&["FL_hip", "FL_thigh"]),
            position: vec![0.1, 0.2],
            ..Default::default()
        };
        let all = only(msg, &names(&["joint1"])).unwrap_err();
        assert_eq!(all, ["FL_hip", "FL_thigh"]);
        let text = stray("joint_states", &all);
        assert!(text.contains("only FL_hip, FL_thigh."), "{text}");
    }

    #[test]
    fn knows_the_joints_of_the_repos_arm() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let cfg = RobotConfig::load(format!("{root}/robots/arm6.toml")).unwrap();
        let found = names_of(cfg.arm().unwrap()).unwrap();
        assert!(found.len() >= 6, "{found:?}");
    }
}
