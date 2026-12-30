//! The arm part of a robot over ROS 2: an arm robot's, or the arms that a
//! wheeled or walking robot carries. The first arm's joints come on
//! `joint_states`, its moves go on `joint_trajectory`, and its gripper is
//! told on `gripper` or by a GripperCommand action. Each arm beside it, from
//! the robot file's `more_arms`, has the same three under its name, such as
//! `left/joint_states`, `left/joint_trajectory` and `left/gripper`, with its
//! own joint names: the brain calls them "left/<joint>". Its `topics` table
//! in the robot file gives other topics for any of the three.

use crate::ros::{Latest, Link, grip_action, grip_trajectory};
use anyhow::Context;
use robo_brain::kinematics::Chain;
use robo_msgs::{Arm, Command, JointState, JointTrajectory, RobotConfig, Tool, ToolOutput};

/// One of the robot's arms on the connection.
struct OneArm {
    /// "" for the first; "<name>/" for those beside it, whose joints the
    /// brain calls so, and whose topics are under its name.
    prefix: String,
    joints: Latest<JointState>,
    /// The joints to keep, by name: others in the same message, such as a
    /// walking robot's legs, are left out. Empty: all of them.
    names: Vec<String>,
    joint_states: String,
    trajectory: String,
    gripper: String,
    /// The arm's tools, and which one is fitted.
    tools: Vec<Tool>,
    fitted: usize,
    /// Its newest joints, with `prefix` before their names: for a robot
    /// with several arms, whose joints the brain gets in one message.
    last: Option<JointState>,
}

pub(crate) struct ArmPart {
    /// The first arm first, then those of `more_arms`.
    arms: Vec<OneArm>,
    /// Why the first arm's joints are not used: the robot sends other
    /// joints only.
    stray: Option<String>,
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
        let mut arms = vec![OneArm {
            prefix: String::new(),
            joints: link.latest(&topics.joint_states)?,
            names,
            joint_states: topics.joint_states.trim().to_owned(),
            trajectory: topics.joint_trajectory.clone(),
            gripper: topics.gripper.clone(),
            tools,
            fitted,
            last: None,
        }];
        for arm in cfg.more_arms() {
            let name = arm.name.trim();
            let joint_states = arm.topic_of("joint_states");
            arms.push(OneArm {
                prefix: format!("{name}/"),
                joints: link.latest(&joint_states)?,
                // Its own topic has its joints only.
                names: Vec::new(),
                joint_states,
                trajectory: arm.topic_of("joint_trajectory"),
                gripper: arm.topic_of("gripper"),
                tools: arm.tools(),
                fitted: arm.start_index(),
                last: None,
            });
        }
        Ok(Self { arms, stray: None })
    }

    /// The arms' newest joint states, if any came since the last call: of
    /// every arm in one message, those beside the first with their names in
    /// front, as the brain knows them.
    pub fn joints(&mut self) -> Option<JointState> {
        let several = self.arms.len() > 1;
        let mut new = false;
        for (k, arm) in self.arms.iter_mut().enumerate() {
            let Some(msg) = arm.joints.take() else {
                continue;
            };
            match only(msg, &arm.names) {
                Ok(mut kept) => {
                    if k == 0 {
                        self.stray = None;
                    }
                    for name in &mut kept.name {
                        name.insert_str(0, &arm.prefix);
                    }
                    if !several {
                        return Some(kept);
                    }
                    arm.last = Some(kept);
                    new = true;
                }
                Err(all) => {
                    if k == 0 && self.stray.is_none() {
                        self.stray = Some(stray(&arm.joint_states, &all));
                    }
                }
            }
        }
        if !new {
            return None;
        }
        Some(together(self.arms.iter().filter_map(|a| a.last.as_ref())))
    }

    /// What the user should know, such as that the arm's joints do not come.
    pub fn status(&self) -> Option<String> {
        self.stray.clone()
    }

    /// Sends a command for an arm: a move, of the first arm or of one beside
    /// it by its joints' names, or one for the first arm's tool. Velocities
    /// are for the robot's base.
    pub fn send(&mut self, link: &Link, cmd: &Command) -> anyhow::Result<()> {
        match cmd {
            Command::Trajectory(t) => {
                let prefixes: Vec<&str> = self.arms.iter().map(|a| a.prefix.as_str()).collect();
                let (k, own) = route(t, &prefixes)?;
                let topic = &self.arms[k].trajectory;
                match own {
                    Some(own) => link.publish(topic, &own, true),
                    None => link.publish(topic, t, true),
                }
            }
            Command::Velocity(_) => anyhow::bail!("an arm only understands trajectories"),
            _ => self.arms[0].tool(link, cmd),
        }
    }

    /// Sends a command for the tool of the arm called `arm`, one of those
    /// beside the first: `Command::Gripper` or `Command::UseTool`.
    pub fn send_to(&mut self, link: &Link, arm: &str, cmd: &Command) -> anyhow::Result<()> {
        let found =
            (self.arms.iter_mut().skip(1)).find(|a| a.prefix.strip_suffix('/') == Some(arm.trim()));
        let found = found.with_context(|| format!("the robot has no other arm called '{arm}'"))?;
        found.tool(link, cmd)
    }
}

impl OneArm {
    /// Turns the arm's tool on or off, or fits it with another.
    fn tool(&mut self, link: &Link, cmd: &Command) -> anyhow::Result<()> {
        match cmd {
            Command::Gripper(on) => {
                let tool = self.tools.get(self.fitted);
                let tool = tool.context("this arm has no tools")?;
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
            Command::Trajectory(_) | Command::Velocity(_) => {
                anyhow::bail!("only a tool's command goes to an arm's tool")
            }
        }
    }
}

/// Which arm a trajectory moves, by its joints' names, the first arm being
/// 0: one beside it when all its names start with that arm's prefix, such
/// as "left/". For one beside it, also the trajectory with its own names,
/// as its driver knows them. One trajectory moves one arm.
fn route(
    t: &JointTrajectory,
    prefixes: &[&str],
) -> anyhow::Result<(usize, Option<JointTrajectory>)> {
    let of = |name: &str| (prefixes.iter().skip(1)).position(|p| name.starts_with(p));
    let mut arms = t.joint_names.iter().map(|n| of(n));
    let first = arms.next().flatten();
    anyhow::ensure!(
        arms.all(|k| k == first),
        "a trajectory moves one arm at a time: its joints are of several arms"
    );
    let Some(k) = first else {
        return Ok((0, None));
    };
    let prefix = prefixes[k + 1];
    let names = t.joint_names.iter().map(|n| n[prefix.len()..].to_owned());
    let own = JointTrajectory {
        joint_names: names.collect(),
        ..t.clone()
    };
    Ok((k + 1, Some(own)))
}

/// The joints of several arms in one message, in their order. Values that
/// one of them leaves out are left out for all.
fn together<'a>(all: impl Iterator<Item = &'a JointState> + Clone) -> JointState {
    let whole = |values: fn(&JointState) -> &[f64]| {
        if all.clone().all(|j| values(j).len() == j.name.len()) {
            all.clone()
                .flat_map(|j| values(j).iter().copied())
                .collect()
        } else {
            Vec::new()
        }
    };
    JointState {
        header: all
            .clone()
            .next()
            .map(|j| j.header.clone())
            .unwrap_or_default(),
        name: all.clone().flat_map(|j| j.name.iter().cloned()).collect(),
        position: whole(|j| j.position.as_slice()),
        velocity: whole(|j| j.velocity.as_slice()),
        effort: whole(|j| j.effort.as_slice()),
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
    fn a_trajectory_goes_to_the_arm_whose_joints_it_moves() {
        let t = |all: &[&str]| JointTrajectory {
            joint_names: names(all),
            ..Default::default()
        };
        let prefixes = ["", "left/", "right/"];
        let (k, own) = route(&t(&["joint1", "joint2"]), &prefixes).unwrap();
        assert_eq!((k, own), (0, None));
        let (k, own) = route(&t(&["right/joint1", "right/joint2"]), &prefixes).unwrap();
        assert_eq!(k, 2);
        assert_eq!(own.unwrap().joint_names, ["joint1", "joint2"]);
        // One arm at a time.
        assert!(route(&t(&["left/joint1", "joint2"]), &prefixes).is_err());
        assert!(route(&t(&["left/joint1", "right/joint1"]), &prefixes).is_err());
    }

    #[test]
    fn the_brain_gets_every_arms_joints_at_once() {
        let first = JointState {
            name: names(&["joint1"]),
            position: vec![0.1],
            velocity: vec![1.0],
            ..Default::default()
        };
        let left = JointState {
            name: names(&["left/joint1"]),
            position: vec![0.2],
            ..Default::default()
        };
        let both = together([&first, &left].into_iter());
        assert_eq!(both.name, ["joint1", "left/joint1"]);
        assert_eq!(both.position, [0.1, 0.2]);
        // The left arm does not say how fast it turns.
        assert!(both.velocity.is_empty());
    }

    #[test]
    fn knows_the_joints_of_the_repos_arm() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let cfg = RobotConfig::load(format!("{root}/robots/arm6.toml")).unwrap();
        let found = names_of(cfg.arm().unwrap()).unwrap();
        assert!(found.len() >= 6, "{found:?}");
    }
}
