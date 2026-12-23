//! Universal Robots, e-Series and CB3 with a recent PolyScope. Joint angles
//! come from the controller's RTDE interface, and motions go there as small
//! programs. The robot must be in remote control mode.

use crate::{Address, CONNECT_AGAIN, RobotLink, cannot_switch, dial, lock};
use anyhow::{Context, bail, ensure};
use robo_msgs::{
    Command, Header, JointState, JointTrajectory, RobotConfig, RobotKind, Sensors, Tool, ToolOutput,
};
use std::fmt::Write as _;
use std::io::{Read, Write};
use std::net::{Shutdown, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::Duration;

pub(crate) const RTDE_PORT: u16 = 30004;
pub(crate) const SCRIPT_PORT: u16 = 30002;

const JOINTS: [&str; 6] = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
];

#[derive(Default)]
struct Shared {
    joints: Option<JointState>,
    robot_mode: i32,
    safety_mode: i32,
    heard: bool,
    closed: bool,
}

pub(crate) struct Ur {
    rtde: TcpStream,
    script: TcpStream,
    shared: Arc<Mutex<Shared>>,
    moving: bool,
    /// Whether `send` has said once that the connection ended. The status
    /// keeps saying it.
    told: bool,
    /// The arm's tools, and which one is fitted.
    tools: Vec<Tool>,
    fitted: usize,
}

impl Ur {
    pub fn connect(cfg: &RobotConfig, address: &Address) -> anyhow::Result<Self> {
        let host = address
            .connect
            .as_deref()
            .context("enter the robot's IP address")?;
        let mut rtde = dial(&format!("{host}:{RTDE_PORT}"))?;
        rtde.set_read_timeout(Some(Duration::from_secs(3)))?;
        // Protocol version 2.
        write_packet(&mut rtde, b'V', &2u16.to_be_bytes())?;
        ensure!(
            answer(&mut rtde, b'V')? == [1],
            "the controller's software is too old"
        );
        let mut recipe = 50f64.to_be_bytes().to_vec();
        recipe.extend(b"timestamp,actual_q,actual_qd,robot_mode,safety_mode");
        write_packet(&mut rtde, b'O', &recipe)?;
        let types = answer(&mut rtde, b'O')?;
        let types = String::from_utf8_lossy(types.get(1..).unwrap_or_default()).into_owned();
        ensure!(
            types == "DOUBLE,VECTOR6D,VECTOR6D,INT32,INT32",
            "the controller offers other data than expected: {types}"
        );
        write_packet(&mut rtde, b'S', &[])?;
        ensure!(
            answer(&mut rtde, b'S')? == [1],
            "the controller refuses to send data"
        );

        let script = dial(&format!("{host}:{SCRIPT_PORT}"))?;
        script.set_write_timeout(Some(Duration::from_secs(1)))?;
        // This port also sends data all the time. Unread, it would fill up and
        // the controller would close it.
        let mut unread = script.try_clone()?;
        std::thread::spawn(move || {
            let _ = std::io::copy(&mut unread, &mut std::io::sink());
        });

        let shared = Arc::new(Mutex::new(Shared::default()));
        let (mut read, write) = (rtde.try_clone()?, shared.clone());
        std::thread::spawn(move || {
            while let Ok((kind, data)) = read_packet(&mut read) {
                if kind == b'U'
                    && let Some(state) = parse(&data)
                {
                    *lock(&write) = state;
                }
            }
            lock(&write).closed = true;
        });
        Ok(Self {
            rtde,
            script,
            shared,
            moving: false,
            told: false,
            tools: match &cfg.kind {
                RobotKind::Arm(a) => a.tools(),
                _ => Vec::new(),
            },
            fitted: match &cfg.kind {
                RobotKind::Arm(a) => a.start_index(),
                _ => 0,
            },
        })
    }
}

fn write_packet(s: &mut TcpStream, kind: u8, data: &[u8]) -> anyhow::Result<()> {
    let mut packet = (data.len() as u16 + 3).to_be_bytes().to_vec();
    packet.push(kind);
    packet.extend(data);
    Ok(s.write_all(&packet)?)
}

fn read_packet(s: &mut TcpStream) -> anyhow::Result<(u8, Vec<u8>)> {
    let mut head = [0; 3];
    s.read_exact(&mut head)?;
    let size = u16::from_be_bytes([head[0], head[1]])
        .checked_sub(3)
        .context("invalid packet")?;
    let mut data = vec![0; size.into()];
    s.read_exact(&mut data)?;
    Ok((head[2], data))
}

/// The next packet of that kind; text messages may come in between.
fn answer(s: &mut TcpStream, kind: u8) -> anyhow::Result<Vec<u8>> {
    for _ in 0..20 {
        let (k, data) = read_packet(s).context("no answer from the controller")?;
        if k == kind {
            return Ok(data);
        }
    }
    bail!("the controller gives unexpected answers")
}

fn parse(data: &[u8]) -> Option<Shared> {
    // One byte for the number of the recipe, then the values in its order.
    let data = data.get(1..)?;
    let double = |i: usize| Some(f64::from_be_bytes(data.get(i..i + 8)?.try_into().ok()?));
    let int = |i: usize| Some(i32::from_be_bytes(data.get(i..i + 4)?.try_into().ok()?));
    let six = |at: usize| {
        (0..6)
            .map(|j| double(at + 8 * j))
            .collect::<Option<Vec<f64>>>()
    };
    Some(Shared {
        joints: Some(JointState {
            header: Header::new(double(0)?, ""),
            name: JOINTS.map(String::from).to_vec(),
            position: six(8)?,
            velocity: six(56)?,
            ..Default::default()
        }),
        robot_mode: int(104)?,
        safety_mode: int(108)?,
        heard: true,
        closed: false,
    })
}

/// A program that follows the trajectory, or stops.
fn program(t: &JointTrajectory) -> anyhow::Result<String> {
    let order: Vec<usize> = JOINTS
        .iter()
        .map(|j| t.joint_names.iter().position(|n| n == j))
        .collect::<Option<_>>()
        .context("the robot file's joints do not have Universal Robots' names")?;
    let mut out = String::from("def robo_sim():\n");
    if t.points.len() > 1 {
        let mut before = 0.0;
        for p in &t.points {
            let time = p.time_from_start.secs();
            let q: Vec<f64> = order
                .iter()
                .filter_map(|&i| p.positions.get(i))
                .copied()
                .collect();
            ensure!(
                q.len() == 6 && q.iter().all(|v| v.is_finite()) && time > before,
                "invalid trajectory"
            );
            // The controller fills in the steps between the points.
            writeln!(
                out,
                "  servoj({q:.6?}, t={:.4}, lookahead_time=0.1, gain=300)",
                time - before
            )?;
            before = time;
        }
        // `servoj` trails behind a little. This closes the rest of the gap.
        let last = t.points.last().context("no points")?;
        let q: Vec<f64> = order.iter().map(|&i| last.positions[i]).collect();
        writeln!(
            out,
            "  servoj({q:.6?}, t=0.5, lookahead_time=0.1, gain=300)"
        )?;
    }
    out.push_str("  stopj(4.0)\nend\n");
    Ok(out)
}

impl RobotLink for Ur {
    fn sensors(&mut self) -> Sensors {
        Sensors {
            joints: lock(&self.shared).joints.take(),
            ..Default::default()
        }
    }

    fn send(&mut self, cmd: &Command) -> anyhow::Result<()> {
        // Nothing more is sent once the connection ended. That is said once:
        // the status keeps saying it.
        if lock(&self.shared).closed && std::mem::replace(&mut self.told, true) {
            return Ok(());
        }
        if let Some(problem) = self.status() {
            bail!(problem);
        }
        let t = match cmd {
            Command::Trajectory(t) => t,
            Command::Gripper(on) => {
                let tool = self.tools.get(self.fitted);
                let program = switch(tool.context("this robot has no tools")?, *on)?;
                self.moving = false;
                return self
                    .script
                    .write_all(program.as_bytes())
                    .context("cannot send to the robot");
            }
            Command::UseTool(name) => {
                let tools = &self.tools;
                self.fitted = (tools.iter().position(|t| t.name == name.as_str()))
                    .with_context(|| format!("the robot file has no tool '{name}'"))?;
                return Ok(());
            }
            Command::Velocity(_) => bail!("an arm only understands trajectories"),
        };
        self.moving = t.points.len() > 1;
        self.script
            .write_all(program(t)?.as_bytes())
            .context("cannot send to the robot")
    }

    fn status(&self) -> Option<String> {
        let s = lock(&self.shared);
        if s.closed {
            return Some(format!("The robot closed the connection. {CONNECT_AGAIN}"));
        }
        if !s.heard {
            return None;
        }
        problem(s.robot_mode, s.safety_mode).map(String::from)
    }
}

/// A program that turns the tool on or off.
fn switch(tool: &Tool, on: bool) -> anyhow::Result<String> {
    let on = if on { "True" } else { "False" };
    let set = match &tool.output {
        Some(ToolOutput::UrDigital { pin, cabinet }) => {
            let place = if *cabinet { "standard" } else { "tool" };
            format!("set_{place}_digital_out({pin}, {on})")
        }
        // Most grippers on a UR hang on the tool's first digital output.
        None if tool.fingers.is_some() => format!("set_tool_digital_out(0, {on})"),
        _ => return Err(cannot_switch(tool)),
    };
    Ok(format!("def grip():\n  {set}\nend\n"))
}

const SAFEGUARD: &str = "Safeguard stop: something such as a light curtain or a door is \
                         open. Close it, and the robot can go on.";
const EMERGENCY: &str = "Emergency stop. Release the emergency stop button, then reset it on \
                         the teach pendant.";

/// Why the controller would not run a program, from its robot mode and safety
/// mode as RTDE reports them. None: it would.
fn problem(robot_mode: i32, safety_mode: i32) -> Option<&'static str> {
    Some(match (robot_mode, safety_mode) {
        (_, 3) => "Protective stop. Release it on the teach pendant.",
        // The safeguard input is open, also in automatic mode.
        (_, 5 | 12) => SAFEGUARD,
        (_, 6 | 7) => EMERGENCY,
        (_, 13) => "Hold the enabling switch in its middle position to let the robot move.",
        // Recovery, violation and fault.
        (_, 4 | 8 | 9) => "The robot's safety system reports a fault: see the teach pendant.",
        // Normal and reduced.
        (7, 1 | 2) => return None,
        (7, _) => "The robot's safety system does not let it move now: see the teach pendant.",
        _ => "The robot is off. Switch it on and release the brakes on the teach pendant.",
    })
}

impl Drop for Ur {
    fn drop(&mut self) {
        if self.moving {
            let _ = self
                .script
                .write_all(b"def robo_sim():\n  stopj(4.0)\nend\n");
        }
        // Ends the threads.
        let _ = self.rtde.shutdown(Shutdown::Both);
        let _ = self.script.shutdown(Shutdown::Both);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robo_msgs::{JointTrajectoryPoint, Time};

    #[test]
    fn every_safety_stop_is_told() {
        assert_eq!(problem(7, 1), None);
        assert_eq!(problem(7, 2), None);
        assert!(problem(7, 5).unwrap().starts_with("Safeguard stop"));
        assert!(problem(7, 12).unwrap().starts_with("Safeguard stop"));
        assert!(problem(7, 7).unwrap().starts_with("Emergency stop"));
        assert!(problem(7, 13).unwrap().contains("enabling switch"));
        for fault in [4, 8, 9, 10, 11] {
            assert!(problem(7, fault).is_some(), "{fault}");
        }
        assert!(problem(3, 1).unwrap().contains("off"));
    }

    #[test]
    fn tools_are_switched_by_their_outputs() -> anyhow::Result<()> {
        let text = "name = \"Arm\"\nconnection = \"ur\"\n[type.arm]\nurdf = \"arm.urdf\"\n\
                    tool_link = \"tool0\"\nhome = [0.0]\nspeed = 0.5\n\
                    [type.arm.gripper]\njoints = [\"a\"]\nopen = [0.05]\nclosed = [0.0]\n\
                    [[type.arm.tool]]\nuse = \"suction\"\n\
                    output = { kind = \"ur-digital\", pin = 3, cabinet = true }\n\
                    [[type.arm.tool]]\nuse = \"pen\"\n";
        let RobotKind::Arm(arm) = RobotConfig::parse(text)?.kind else {
            bail!("not an arm");
        };
        let tools = arm.tools();
        // As before: the gripper on the tool's first output.
        assert_eq!(
            switch(&tools[0], true)?,
            "def grip():\n  set_tool_digital_out(0, True)\nend\n"
        );
        let standard = switch(&tools[1], false)?;
        assert!(standard.contains("set_standard_digital_out(3, False)"));
        let pen = switch(&tools[2], true).err().map(|e| e.to_string());
        assert!(pen.is_some_and(|e| e.contains("'pen' cannot be turned on")));
        Ok(())
    }

    #[test]
    fn programs_use_the_controllers_joint_order() {
        let mut names: Vec<String> = JOINTS.map(String::from).to_vec();
        names.swap(0, 2);
        let point = |t: f64| JointTrajectoryPoint {
            positions: vec![0.3, 0.2, 0.1, 0.4, 0.5, 0.6],
            time_from_start: Time::from_secs(t),
            ..Default::default()
        };
        let t = JointTrajectory {
            joint_names: names,
            points: vec![point(0.05), point(0.1)],
            ..Default::default()
        };
        let text = program(&t).unwrap();
        assert!(
            text.contains("servoj([0.100000, 0.200000, 0.300000, 0.400000"),
            "{text}"
        );
        assert!(text.contains("t=0.0500"), "{text}");
        let stop = JointTrajectory {
            points: vec![point(0.2)],
            ..t
        };
        assert_eq!(
            program(&stop).unwrap(),
            "def robo_sim():\n  stopj(4.0)\nend\n"
        );
    }
}
