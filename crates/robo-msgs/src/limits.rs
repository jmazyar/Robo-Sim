//! How fast a robot may be moved directly: by the Drive pad, the keys, or a
//! program's `drive`. The same limits count in a simulation and on a real
//! robot.

use crate::{Drive, RobotKind, Twist};

/// How fast a robot may go ahead, turn, go sideways, and climb, in m/s and
/// rad/s. Sideways and climbing are 0 for robots that cannot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    pub ahead: f64,
    pub turn: f64,
    pub aside: f64,
    pub climb: f64,
}

/// None for arms, which do not drive.
pub fn of(kind: &RobotKind) -> Option<Limits> {
    let limits = match kind {
        RobotKind::Mobile(m) => {
            let omni = m.drive == Drive::Omni;
            Limits {
                ahead: m.max_speed,
                turn: m.max_turn,
                aside: if omni { m.max_speed } else { 0.0 },
                climb: 0.0,
            }
        }
        RobotKind::Legged(l) => Limits {
            ahead: l.max_speed,
            turn: l.max_turn,
            aside: sideways(l.max_sideways, l.max_speed),
            climb: 0.0,
        },
        RobotKind::Drone(d) => Limits {
            ahead: d.max_speed,
            turn: 1.0,
            aside: d.max_speed,
            climb: d.max_climb,
        },
        RobotKind::Arm(_) => return None,
    };
    Some(limits)
}

/// How fast a legged robot steps sideways when told to. Most can, even
/// those whose file has no sideways speed, such as files from before there
/// was one: they get half their speed ahead.
fn sideways(max_sideways: f64, max_speed: f64) -> f64 {
    if max_sideways > 0.0 {
        max_sideways
    } else {
        max_speed / 2.0
    }
}

impl Limits {
    /// `twist` within the limits, each axis on its own. Rolling and pitching
    /// are not allowed, and what is not a number is 0.
    pub fn clamp(&self, twist: &Twist) -> Twist {
        let [x, y, z] = twist.linear;
        Twist {
            linear: [
                within(x, self.ahead),
                within(y, self.aside),
                within(z, self.climb),
            ],
            angular: [0.0, 0.0, within(twist.angular[2], self.turn)],
        }
    }
}

/// `value` between -`most` and `most`. A limit that is not a number, or a
/// value that is not, gives 0: when in doubt, the robot stands still.
fn within(value: f64, most: f64) -> f64 {
    let most = if most.is_finite() { most.abs() } else { 0.0 };
    if value.is_finite() {
        value.clamp(-most, most)
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::RobotConfig;

    fn twist(linear: [f64; 3], turn: f64) -> Twist {
        Twist {
            linear,
            angular: [0.0, 0.0, turn],
        }
    }

    #[test]
    fn each_axis_is_limited_on_its_own() -> anyhow::Result<()> {
        // Two driven wheels: 1.2 m/s, 1.5 rad/s, and never sideways.
        let amr = RobotConfig::parse(include_str!("../../../robots/amr.toml"))?;
        let limits = of(&amr.kind).unwrap();
        let fast = limits.clamp(&twist([5.0, 1.0, 1.0], -9.0));
        assert_eq!(fast, twist([1.2, 0.0, 0.0], -1.5));
        // Slow enough already: unchanged.
        let slow = twist([0.5, 0.0, 0.0], 0.2);
        assert_eq!(limits.clamp(&slow), slow);
        // What is not a number stops.
        let broken = limits.clamp(&twist([f64::NAN, 0.0, 0.0], f64::INFINITY));
        assert_eq!(broken, Twist::default());
        Ok(())
    }

    #[test]
    fn drones_climb_and_sink_within_their_climb() -> anyhow::Result<()> {
        let text = include_str!("../../../robots/quadcopter.toml");
        let drone = RobotConfig::parse(text)?;
        let RobotKind::Drone(d) = &drone.kind else {
            panic!("not a drone");
        };
        let limits = of(&drone.kind).unwrap();
        assert!(limits.ahead > 0.0 && limits.aside > 0.0 && limits.climb > 0.0);
        let up = limits.clamp(&twist([0.0, 0.0, 50.0], 0.0));
        assert_eq!(up.linear[2], d.max_climb);
        let down = limits.clamp(&twist([0.0, 0.0, -50.0], 0.0));
        assert_eq!(down.linear[2], -d.max_climb);
        let ahead = limits.clamp(&twist([50.0, -50.0, 0.0], 0.0));
        assert_eq!(ahead.linear[..2], [d.max_speed, -d.max_speed]);
        Ok(())
    }

    #[test]
    fn legged_robots_step_sideways_and_arms_do_not_drive() -> anyhow::Result<()> {
        let dog = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.3, 0.4]\nmass = 15.0\n\
                   max_speed = 1.0\nmax_accel = 1.0\nmax_turn = 1.0\n";
        // A file without a sideways speed gets half its speed ahead.
        let limits = of(&RobotConfig::parse(dog)?.kind).unwrap();
        assert_eq!(limits.aside, 0.5);
        let given = dog.replace("max_turn = 1.0\n", "max_turn = 1.0\nmax_sideways = 0.3\n");
        let limits = of(&RobotConfig::parse(&given)?.kind).unwrap();
        assert_eq!((limits.aside, limits.climb), (0.3, 0.0));
        let arm = RobotConfig::parse(include_str!("../../../robots/arm6.toml"))?;
        assert!(of(&arm.kind).is_none());
        Ok(())
    }
}
