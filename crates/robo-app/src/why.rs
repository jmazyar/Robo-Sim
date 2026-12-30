//! What to try when the robot stopped or does not start: from the messages of
//! the brain, the connection, Nav2, MoveIt and the robot's SLAM.

use crate::session::Session;
use robo_brain::State;
use robo_msgs::{Connection, RobotKind};

const HEARD_NOTHING: &str =
    "Nothing comes from the robot. Is it on, and is the Zenoh bridge or its adapter running?";
const CHECK_ADDRESS: &str =
    "Check the address, and that this computer reaches the robot, such as with ping.";
const DOMAIN: &str = "For ROS 2, the bridge needs the robot's ROS_DOMAIN_ID and ROS_DISTRO.";
/// When nothing comes from the robot.
const SILENT: [&str; 3] = [HEARD_NOTHING, CHECK_ADDRESS, DOMAIN];
const CHOOSE_TOPIC: &str =
    "On the first page, choose the robot's topic from the list of its topics.";
const WINDOW: &str =
    "The app was busy for two seconds, so the robot was stopped to be safe. Give the goal again.";
const NAV2_START: &str =
    "Start Nav2 on the robot, such as with nav2_bringup's navigation_launch.py.";
const NAV2_NAME: &str = "The first page lists the robot's topics. If Nav2's action is not 'navigate_to_pose', put its name under [topics] as navigate.";
const NAV2_COSTMAP: &str =
    "Show the costmaps: a goal inside an obstacle, or in the edge around it, cannot be reached.";
const NAV2_POSE: &str = "If the robot is lost on its map, tell it where it stands with Set pose.";
const NAV2_LOG: &str = "Nav2's log on the robot tells more, such as which of its parts failed.";
const MOVEIT_START: &str = "Start MoveIt's move_group on the robot.";
const MOVEIT_NAME: &str =
    "If MoveIt's action is not 'move_action', put its name under [topics] as move_group.";
const MOVEIT_GROUP: &str = "Type the planning group of the robot's MoveIt setup, as its SRDF names it, under Who does what.";
const MOVEIT_SCENE: &str = "MoveIt plans around its own planning scene. Look at it in RViz: is something there that is not, or is the arm where it is?";
const MOVEIT_LINE: &str =
    "Straight moves need MoveIt's Pilz planner. Without it, use a normal move.";
const ARM_REACH: &str =
    "Choose a point closer to the arm's base, or let the tool point another way.";
const ARM_SCENE: &str =
    "Move the goal, or remove what is in the way in the scene editor, if it is not really there.";
const ARM_FREE: &str = "Move the arm away from it first, such as with a step upwards.";
const ARM_LINE: &str = "Use a normal move, or a line that stays on one side of the arm.";
const ARM_HELD: &str = "The arm did not get where it should, such as when it touched something or its controller stopped. Look at the robot, then give the goal again.";
const GRIPPER: &str = "Add the gripper to the robot file, under [type.arm.gripper], or for an \
                       arm that a robot carries, such as [type.legged.arm.gripper].";
const FIT_TOOL: &str =
    "Choose a tool in Move the arm, or in a program with robot.use_tool(\"gripper\").";
const SLAM_RUNNING: &str = "Check that the SLAM package runs on the robot, and that it is the one chosen under Who does what.";
const SLAM_PLACE: &str = "If its services are elsewhere, such as in a namespace, put their place under [topics] as slam_services.";
const WAY_GOAL: &str = "Choose a goal further from walls: the robot keeps room for its own size.";
const WAY_GAP: &str = "Gaps narrower than the robot are closed for it. A wall on the map that is not really there closes them too: start the map again, or drive by hand.";
const KEEP_OUT: &str = "Choose a goal outside the zone, or change the zone in the scene editor.";
const STEEP: &str = "Choose a goal on flatter ground, or raise max_slope in the robot file if it really climbs steeper ground.";
const FAR: &str = "Choose a closer goal, or start the robot nearer to it: its map covers the \
                   scene, or at least 40 m around where it began, and at most 200 m a side.";
const LOST: &str = "Turn it a little where it stands, or put it at the start of the scene, and choose it on the Drive page.";

/// No tips.
const NONE: &[&str] = &[];

/// What to try: tips of fixed text, or one made for the robot.
pub enum Tips {
    Fixed(&'static [&'static str]),
    Made(String),
}

impl Tips {
    pub fn is_empty(&self) -> bool {
        matches!(self, Tips::Fixed([]))
    }

    pub fn iter(&self) -> impl Iterator<Item = &str> {
        let (fixed, made) = match self {
            Tips::Fixed(fixed) => (*fixed, None),
            Tips::Made(made) => (NONE, Some(made.as_str())),
        };
        fixed.iter().copied().chain(made)
    }
}

/// What to try now, if anything. Most tips are fixed text, so that nothing
/// is made in every frame.
pub fn tips(session: &Session) -> Tips {
    let state = session.view.state;
    if state == State::NoSensors && session.is_real() {
        return no_data(session);
    }
    let text = match (&session.view.reason, &session.error) {
        (Some(reason), _) => reason.as_str(),
        (None, Some(error)) => error.as_str(),
        (None, None) if state == State::Blocked => "No way to the goal",
        (None, None) => return Tips::Fixed(NONE),
    };
    Tips::Fixed(for_message(text))
}

/// What to try after this message.
fn for_message(text: &str) -> &'static [&'static str] {
    let has = |words: &str| text.contains(words);
    if has("Nav2 did not take") {
        &[NAV2_START, NAV2_NAME]
    } else if has("Nav2") {
        &[NAV2_COSTMAP, NAV2_POSE, NAV2_LOG]
    } else if has("MoveIt did not take") {
        &[MOVEIT_START, MOVEIT_NAME]
    } else if has("planning group") {
        &[MOVEIT_GROUP]
    } else if has("MoveIt") {
        &[MOVEIT_SCENE, MOVEIT_LINE, ARM_REACH]
    } else if has("cannot reach") {
        &[ARM_REACH]
    } else if has("in the way") {
        &[ARM_SCENE]
    } else if has("Too close already") {
        &[ARM_FREE]
    } else if has("turn over") {
        &[ARM_LINE]
    } else if has("holds the arm") {
        &[ARM_HELD]
    } else if has("No tool is fitted") {
        &[FIT_TOOL]
    } else if has("no gripper") {
        &[GRIPPER]
    } else if has("Nothing was heard") {
        &SILENT
    } else if has("did not respond") {
        &[WINDOW]
    } else if has("SLAM") {
        &[SLAM_RUNNING, SLAM_PLACE]
    } else if has("cannot tell where it stands") {
        &[LOST]
    } else if has("too close to an obstacle") {
        &[WAY_GOAL]
    } else if has("zone to keep out of") {
        &[KEEP_OUT]
    } else if has("too steep") {
        &[STEEP]
    } else if has("too far away") {
        &[FAR]
    } else if has("No way") {
        &[WAY_GOAL, WAY_GAP]
    } else {
        &[]
    }
}

/// What does not arrive from the real robot, while its brain waits for it.
fn no_data(session: &Session) -> Tips {
    let Some(real) = session.real_robot() else {
        return Tips::Fixed(NONE);
    };
    if real.silence.is_none_or(|s| s > 2.0) {
        return Tips::Fixed(&SILENT);
    }
    let topics = &session.cfg.topics;
    // Messages per second: position, laser, and joints. A robot that
    // carries an arm needs its position first.
    let (rate, what, topic) = match session.cfg.kind {
        RobotKind::Arm(_) => (real.rates[2], "joint values", &topics.joint_states),
        _ => (real.rates[0], "position", &topics.odom),
    };
    if rate > 0.5 {
        return Tips::Fixed(NONE);
    }
    let tip = match session.cfg.connection {
        Connection::Ros2 => format!("No {what} arrives on '{topic}'. {CHOOSE_TOPIC}"),
        _ => format!("No {what} arrives. Is the robot's own software running?"),
    };
    Tips::Made(tip)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn messages_lead_to_their_tips() {
        let nav2 = "Nav2 did not take the goal. Is it running?";
        assert_eq!(for_message(nav2), [NAV2_START, NAV2_NAME]);
        assert_eq!(for_message("Nav2 gave up on the goal.")[0], NAV2_COSTMAP);
        let moveit = "MoveIt has no planning group of that name. Choose the right one.";
        assert_eq!(for_message(moveit), [MOVEIT_GROUP]);
        assert_eq!(for_message("The arm cannot reach this point."), [ARM_REACH]);
        let bare = "No tool is fitted, so there is no gripper: fit one first.";
        assert_eq!(for_message(bare), [FIT_TOOL]);
        let zone = "the goal is in a zone to keep out of";
        assert_eq!(for_message(zone), [KEEP_OUT]);
        let steep = "The goal is on ground too steep for the robot (steeper than its max_slope).";
        assert_eq!(for_message(steep), [STEEP]);
        assert!(for_message("The map was saved.").is_empty());
    }
}
