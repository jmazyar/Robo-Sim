//! Drones with PX4, by MAVLink over UDP.
//!
//! The drone follows velocities in its "offboard" mode. It is armed and takes
//! off with the first goal. When the pilot chooses another mode on the remote
//! control, the adapter lets go and never takes over again by itself.

use crate::{Address, RobotLink};
use anyhow::{Context, bail};
use mavlink::dialects::common::*;
use mavlink::error::MessageReadError;
use mavlink::{MavHeader, MavlinkReader};
use nalgebra::{Matrix3, Quaternion, Rotation3, UnitQuaternion, Vector3};
use robo_msgs::{Command, Header, Odometry, Pose, Sensors, Twist};
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

/// PX4's number for offboard, in the third byte of `custom_mode`.
const OFFBOARD: u32 = 6;
/// PX4 wants to see setpoints for a while before it enters offboard.
const WARM_UP: Duration = Duration::from_millis(1200);
const RETRY: Duration = Duration::from_millis(1500);
/// PX4 sends a heartbeat every second: after this long without one, the
/// status says so.
const SILENT: Duration = Duration::from_secs(2);
const NO_ATTITUDE: &str = "Waiting for the drone's attitude (ATTITUDE_QUATERNION) before \
                           starting the motors.";

struct Vehicle {
    /// Where to send to, and the drone's numbers.
    address: Option<SocketAddr>,
    system: u8,
    component: u8,
    heard: Instant,
    armed: bool,
    mode: u32,
    is_px4: bool,
    /// From the body (x forward, y left, z up) to the world (z up).
    rotation: Option<(Rotation3<f64>, f64)>,
    odom: Option<Odometry>,
    message: Option<String>,
}

struct Shared {
    vehicle: Mutex<Vehicle>,
    closed: AtomicBool,
}

impl Shared {
    fn lock(&self) -> MutexGuard<'_, Vehicle> {
        crate::lock(&self.vehicle)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    /// Nothing is sent: the drone does what the pilot wants.
    Waiting,
    /// Setpoints are sent, and offboard and arming are requested.
    Starting {
        since: Instant,
        asked: Option<Instant>,
    },
    Flying,
    Landing,
    /// The pilot took over.
    Released,
}

pub(crate) struct Px4 {
    socket: UdpSocket,
    shared: Arc<Shared>,
    phase: Phase,
    sequence: u8,
    beat: Option<Instant>,
}

impl Px4 {
    pub fn connect(address: &Address) -> anyhow::Result<Self> {
        let text = address.connect.as_deref().unwrap_or("udpin:0.0.0.0:14540");
        let parse = |a: &str| -> anyhow::Result<SocketAddr> {
            let found = a.to_socket_addrs().ok().and_then(|mut a| a.next());
            found.with_context(|| format!("'{a}' is not a valid address"))
        };
        let (socket, to) = match text.split_once(':') {
            // Wait for the drone, or call it.
            Some(("udpin", on)) => (UdpSocket::bind(parse(on)?), None),
            Some(("udpout", to)) => {
                // From the chosen network adapter, as with Zenoh's `#bind=`.
                let (to, from) = to.split_once("#bind=").unwrap_or((to, "0.0.0.0"));
                (UdpSocket::bind((from, 0)), Some(parse(to)?))
            }
            _ => {
                bail!("the address must look like udpin:0.0.0.0:14540 or udpout:192.168.1.20:14540")
            }
        };
        let socket = socket.with_context(|| format!("cannot open {text}"))?;
        socket.set_read_timeout(Some(Duration::from_millis(200)))?;
        let shared = Arc::new(Shared {
            vehicle: Mutex::new(Vehicle {
                address: to,
                system: 1,
                component: 1,
                heard: Instant::now(),
                armed: false,
                mode: 0,
                is_px4: true,
                rotation: None,
                odom: None,
                message: None,
            }),
            closed: AtomicBool::new(false),
        });
        let (read, write) = (socket.try_clone()?, shared.clone());
        std::thread::spawn(move || listen(&read, &write));
        let mut px4 = Self {
            socket,
            shared,
            phase: Phase::Waiting,
            sequence: 0,
            beat: None,
        };
        px4.heartbeat();
        Ok(px4)
    }

    fn write(&mut self, msg: &MavMessage) {
        let Some(to) = self.shared.lock().address else {
            return;
        };
        // Like a companion computer on board.
        let header = MavHeader {
            system_id: 1,
            component_id: 191,
            sequence: self.sequence,
        };
        self.sequence = self.sequence.wrapping_add(1);
        let mut bytes = Vec::with_capacity(280);
        if mavlink::write_v2_msg(&mut bytes, header, msg).is_ok() {
            // A lost message is replaced soon, and silence shows in the status.
            let _ = self.socket.send_to(&bytes, to);
        }
    }

    fn command(&mut self, command: MavCmd, p1: f32, p2: f32) {
        self.command_with(command, [p1, p2, 0.0, 0.0, 0.0, 0.0, 0.0]);
    }

    fn command_with(&mut self, command: MavCmd, p: [f32; 7]) {
        let (target_system, target_component) = {
            let v = self.shared.lock();
            (v.system, v.component)
        };
        self.write(&MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command,
            param1: p[0],
            param2: p[1],
            param3: p[2],
            param4: p[3],
            param5: p[4],
            param6: p[5],
            param7: p[6],
            target_system,
            target_component,
            ..Default::default()
        }));
    }

    /// Once per second, so that the drone knows the connection is alive.
    fn heartbeat(&mut self) {
        if self
            .beat
            .is_some_and(|b| b.elapsed() < Duration::from_secs(1))
        {
            return;
        }
        self.beat = Some(Instant::now());
        self.write(&MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 0,
            mavtype: MavType::MAV_TYPE_ONBOARD_CONTROLLER,
            autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
            base_mode: MavModeFlag::empty(),
            system_status: MavState::MAV_STATE_ACTIVE,
            mavlink_version: 3,
        }));
        // Position and attitude, every 20 ms.
        for id in [32.0, 31.0] {
            self.command(MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL, id, 20_000.0);
        }
    }

    fn setpoint(&mut self, t: &Twist) {
        let (rotation, system, component) = {
            let v = self.shared.lock();
            (v.rotation, v.system, v.component)
        };
        let Some((rotation, _)) = rotation else {
            return;
        };
        // Only the heading counts: the brain's velocities are level.
        let yaw = rotation[(1, 0)].atan2(rotation[(0, 0)]);
        let v = Rotation3::from_axis_angle(&Vector3::z_axis(), yaw) * Vector3::from(t.linear);
        use PositionTargetTypemask as Ignore;
        self.write(&MavMessage::SET_POSITION_TARGET_LOCAL_NED(
            SET_POSITION_TARGET_LOCAL_NED_DATA {
                vx: v.y as f32,
                vy: v.x as f32,
                vz: -v.z as f32,
                yaw_rate: -t.angular[2] as f32,
                type_mask: Ignore::POSITION_TARGET_TYPEMASK_X_IGNORE
                    | Ignore::POSITION_TARGET_TYPEMASK_Y_IGNORE
                    | Ignore::POSITION_TARGET_TYPEMASK_Z_IGNORE
                    | Ignore::POSITION_TARGET_TYPEMASK_AX_IGNORE
                    | Ignore::POSITION_TARGET_TYPEMASK_AY_IGNORE
                    | Ignore::POSITION_TARGET_TYPEMASK_AZ_IGNORE
                    | Ignore::POSITION_TARGET_TYPEMASK_YAW_IGNORE,
                coordinate_frame: MavFrame::MAV_FRAME_LOCAL_NED,
                target_system: system,
                target_component: component,
                ..Default::default()
            },
        ));
    }
}

impl RobotLink for Px4 {
    fn sensors(&mut self) -> Sensors {
        self.heartbeat();
        Sensors {
            odom: self.shared.lock().odom.take(),
            ..Default::default()
        }
    }

    fn send(&mut self, cmd: &Command) -> anyhow::Result<()> {
        let Command::Velocity(t) = cmd else {
            bail!("a drone only understands velocities")
        };
        let (armed, offboard, is_px4) = {
            let v = self.shared.lock();
            (v.armed, (v.mode >> 16) & 0xff == OFFBOARD, v.is_px4)
        };
        if !is_px4 {
            bail!("this autopilot is not PX4, and others are not supported yet");
        }
        self.phase = match self.phase {
            Phase::Waiting => {
                // Not before the brain wants to go up, or somewhere in flight.
                let wants =
                    t.linear[2] > 0.05 || (armed && t.linear.iter().any(|v| v.abs() > 0.05));
                if !wants {
                    return Ok(());
                }
                Phase::Starting {
                    since: Instant::now(),
                    asked: None,
                }
            }
            Phase::Starting { .. } if armed && offboard => Phase::Flying,
            Phase::Starting { since, asked } => {
                let due = asked.is_none_or(|a| a.elapsed() > RETRY);
                if since.elapsed() > WARM_UP && due {
                    if offboard {
                        self.command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0);
                    } else {
                        self.command(MavCmd::MAV_CMD_DO_SET_MODE, 1.0, OFFBOARD as f32);
                    }
                    Phase::Starting {
                        since,
                        asked: Some(Instant::now()),
                    }
                } else {
                    Phase::Starting { since, asked }
                }
            }
            other => settle(other, armed, offboard),
        };
        match self.phase {
            // Wait on the ground until it is ready to climb.
            Phase::Starting { .. } if !armed => self.setpoint(&Twist::default()),
            Phase::Starting { .. } | Phase::Flying => self.setpoint(t),
            Phase::Waiting | Phase::Landing | Phase::Released => {}
        }
        Ok(())
    }

    fn status(&self) -> Option<String> {
        let v = self.shared.lock();
        let said = v
            .message
            .as_ref()
            .map(|m| format!(" The drone says: {m}"))
            .unwrap_or_default();
        let silence = v.heard.elapsed();
        if silence > SILENT && self.phase != Phase::Released {
            let seconds = silence.as_secs();
            return Some(format!(
                "No heartbeat from the drone for {seconds} s. Check its connection and address."
            ));
        }
        match self.phase {
            Phase::Waiting => None,
            // Setpoints need the heading, which comes with the attitude.
            Phase::Starting { .. } if v.rotation.is_none() => Some(format!("{NO_ATTITUDE}{said}")),
            Phase::Starting { .. } => Some(format!("Starting the motors.{said}")),
            Phase::Flying => v.message.clone(),
            Phase::Landing => Some("Landing.".into()),
            Phase::Released => Some(
                "The pilot or the drone's safety system has taken over. Connect again to continue."
                    .into(),
            ),
        }
    }

    fn can_land(&self) -> bool {
        true
    }

    fn land(&mut self) -> anyhow::Result<()> {
        // Not a number means "here".
        self.command_with(
            MavCmd::MAV_CMD_NAV_LAND,
            [0.0, 0.0, 0.0, f32::NAN, f32::NAN, f32::NAN, 0.0],
        );
        self.phase = Phase::Landing;
        Ok(())
    }
}

impl Drop for Px4 {
    fn drop(&mut self) {
        // PX4 notices the missing setpoints and follows its own fail-safe.
        self.shared.closed.store(true, Ordering::Relaxed);
    }
}

/// What follows `phase` when the app asks for nothing new, now that the drone
/// is `armed` or not and in `offboard` or not.
fn settle(phase: Phase, armed: bool, offboard: bool) -> Phase {
    match phase {
        // Disarmed in flight, by the pilot or by the drone's safety system:
        // the app must never arm it again by itself.
        Phase::Flying if !armed || !offboard => Phase::Released,
        // Down after the landing that the app asked for.
        Phase::Landing if !armed => Phase::Waiting,
        other => other,
    }
}

fn listen(socket: &UdpSocket, shared: &Shared) {
    let mut buffer = [0u8; 2048];
    while !shared.closed.load(Ordering::Relaxed) {
        let Ok((n, from)) = socket.recv_from(&mut buffer) else {
            continue;
        };
        let mut reader = MavlinkReader::new(&buffer[..n]);
        loop {
            let (header, msg) = match reader.read_any_message::<MavMessage>() {
                Ok(m) => m,
                // The end of the packet.
                Err(MessageReadError::Io(_)) => break,
                // A message that this program does not know.
                Err(_) => continue,
            };
            // Component 1 is the autopilot; cameras and radios also talk.
            if header.component_id == 1 {
                let mut v = shared.lock();
                v.address = Some(from);
                v.system = header.system_id as u8;
                v.component = header.component_id;
                v.heard = Instant::now();
                understand(&mut v, &msg);
            }
        }
    }
}

fn understand(v: &mut Vehicle, msg: &MavMessage) {
    match msg {
        MavMessage::HEARTBEAT(m) => {
            v.is_px4 = m.autopilot == MavAutopilot::MAV_AUTOPILOT_PX4;
            v.armed = m
                .base_mode
                .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
            v.mode = m.custom_mode;
        }
        MavMessage::ATTITUDE_QUATERNION(m) => {
            let q = [m.q1, m.q2, m.q3, m.q4].map(f64::from);
            v.rotation = to_z_up(q).map(|r| (r, f64::from(-m.yawspeed)));
        }
        MavMessage::LOCAL_POSITION_NED(m) => {
            let Some((rotation, yaw_rate)) = v.rotation else {
                return;
            };
            let [x, y, z, vx, vy, vz] = [m.x, m.y, m.z, m.vx, m.vy, m.vz].map(f64::from);
            if [x, y, z, vx, vy, vz].iter().any(|v| !v.is_finite()) {
                return;
            }
            let q = UnitQuaternion::from_rotation_matrix(&rotation).coords;
            let velocity = rotation.inverse() * Vector3::new(vy, vx, -vz);
            v.odom = Some(Odometry {
                header: Header::new(f64::from(m.time_boot_ms) / 1000.0, "odom"),
                child_frame_id: "base_link".into(),
                pose: Pose {
                    position: [y, x, -z],
                    orientation: [q.x, q.y, q.z, q.w],
                },
                twist: Twist {
                    linear: velocity.into(),
                    angular: [0.0, 0.0, yaw_rate],
                },
                ..Default::default()
            });
        }
        MavMessage::STATUSTEXT(m) => {
            // Warnings and worse.
            v.message =
                ((m.severity as u32) <= 4).then(|| m.text.to_str().unwrap_or("").to_owned());
        }
        _ => {}
    }
}

/// PX4 turns from forward-right-down to north-east-down. The brain wants
/// forward-left-up to east-north-up.
fn to_z_up([w, x, y, z]: [f64; 4]) -> Option<Rotation3<f64>> {
    let q = UnitQuaternion::try_new(Quaternion::new(w, x, y, z), 1e-6)?;
    let world = Matrix3::new(0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -1.0);
    let body = Matrix3::from_diagonal(&Vector3::new(1.0, -1.0, -1.0));
    let m = world * q.to_rotation_matrix().into_inner() * body;
    Some(Rotation3::from_matrix_unchecked(m))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_drone_disarmed_in_flight_is_not_armed_again() {
        // The pilot disarms, or the drone does after a fail-safe.
        assert_eq!(settle(Phase::Flying, false, true), Phase::Released);
        // The pilot chooses another mode.
        assert_eq!(settle(Phase::Flying, true, false), Phase::Released);
        assert_eq!(settle(Phase::Flying, true, true), Phase::Flying);
        // Released stays released, even when armed and in offboard again.
        assert_eq!(settle(Phase::Released, true, true), Phase::Released);
        // After a landing that the app asked for, it may take off again.
        assert_eq!(settle(Phase::Landing, false, false), Phase::Waiting);
        assert_eq!(settle(Phase::Landing, true, true), Phase::Landing);
    }

    #[test]
    fn axes_are_converted() {
        // Level and facing north: forward is +y in a world with x to the east.
        let r = to_z_up([1.0, 0.0, 0.0, 0.0]).unwrap();
        assert!((r * Vector3::x() - Vector3::y()).norm() < 1e-9);
        assert!((r * Vector3::z() - Vector3::z()).norm() < 1e-9);
        // Facing east, after a quarter turn to the right.
        let h = std::f64::consts::FRAC_1_SQRT_2;
        let r = to_z_up([h, 0.0, 0.0, h]).unwrap();
        assert!((r * Vector3::x() - Vector3::x()).norm() < 1e-9);
        // Left is north then.
        assert!((r * Vector3::y() - Vector3::y()).norm() < 1e-9);
    }
}
