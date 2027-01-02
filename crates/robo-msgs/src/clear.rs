//! Keeping clear of what is close: a robot's `keep_clear`, the same in the
//! simulation and on a real robot.

use crate::{LaserScan, RobotConfig, RobotKind, Twist};

/// The robot's outline around its first lidar, to check the way ahead of a
/// velocity, in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Outline {
    /// How far its front is ahead of its centre, and its sides to each side.
    pub front: f64,
    pub side: f64,
    /// Where the lidar sits: ahead of the centre, and to the left.
    pub lidar: [f64; 2],
}

impl Outline {
    /// For a robot that drives, with a lidar on its body. None otherwise.
    pub fn of(cfg: &RobotConfig) -> Option<Self> {
        let [length, width] = match &cfg.kind {
            RobotKind::Mobile(m) => [m.size[0], m.size[1]],
            RobotKind::Legged(l) => [l.size[0], l.size[1]],
            RobotKind::Drone(d) => [2.0 * d.radius(); 2],
            RobotKind::Arm(_) => return None,
        };
        let lidar = cfg.lidar().filter(|l| l.on.is_none())?;
        Some(Self {
            front: length / 2.0,
            side: width / 2.0,
            lidar: [lidar.position[0], lidar.position[1]],
        })
    }

    /// How much room `scan` leaves ahead of the front and behind the back,
    /// within the robot's width. Infinite if nothing is in the way, or if
    /// the scan does not look that way. What it sees within the outline,
    /// such as a part of the robot, does not count.
    pub fn room(&self, scan: &LaserScan) -> [f64; 2] {
        let [x0, y0] = self.lidar;
        let mut room = [f64::INFINITY; 2];
        for [x, y] in scan.hits() {
            let [x, y] = [x + x0, y + y0];
            if y.abs() > self.side {
                continue;
            }
            if x > self.front {
                room[0] = room[0].min(x - self.front);
            } else if x < -self.front {
                room[1] = room[1].min(-self.front - x);
            }
        }
        room
    }
}

/// Which way keeping clear stopped a velocity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Blocked {
    Ahead,
    Behind,
}

/// `twist` kept `keep` metres clear of what is within `room`, the room ahead
/// of the robot's front and behind its back, as `Outline::room` gives it:
/// its part forward, or backward, slows down to nothing within `keep` of
/// that way's room, and not at all from twice that. Turning and going
/// sideways stay as they are. Which way, if that kept it from going that
/// way. A `keep` of 0 changes nothing.
pub fn slowed(mut twist: Twist, [front, back]: [f64; 2], keep: f64) -> (Twist, Option<Blocked>) {
    if !keep.is_finite() || keep <= 0.0 {
        return (twist, None);
    }
    let forward = twist.linear[0] > 0.0;
    let room = if forward { front } else { back };
    let share = ((room - keep) / keep).clamp(0.0, 1.0);
    let stopped = twist.linear[0] != 0.0 && share <= 0.0;
    twist.linear[0] *= share;
    let way = if forward {
        Blocked::Ahead
    } else {
        Blocked::Behind
    };
    (twist, stopped.then_some(way))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_room_ahead_and_behind_is_within_the_robots_width() {
        let outline = Outline {
            front: 0.35,
            side: 0.25,
            lidar: [0.1, 0.0],
        };
        // A ray straight ahead, one to the left, and one straight back, from
        // the lidar.
        let scan = |to_front: f32, to_back: f32| LaserScan {
            angle_increment: std::f32::consts::FRAC_PI_2,
            angle_max: std::f32::consts::PI,
            range_min: 0.05,
            range_max: 10.0,
            ranges: vec![to_front, 0.1, to_back],
            ..Default::default()
        };
        // What is beside the robot, within its outline, does not count.
        let [front, back] = outline.room(&scan(1.0, 1.0));
        assert!((front - 0.75).abs() < 1e-6 && (back - 0.55).abs() < 1e-6);
        let open = outline.room(&scan(f32::INFINITY, f32::INFINITY));
        assert_eq!(open, [f64::INFINITY; 2]);
    }

    #[test]
    fn a_velocity_keeps_clear_of_what_is_ahead_or_behind() {
        let keep = 0.35;
        let forward = Twist {
            linear: [0.5, 0.0, 0.0],
            angular: [0.0, 0.0, 0.4],
        };
        let far = f64::INFINITY;
        assert_eq!(slowed(forward, [0.75, 0.0], keep), (forward, None));
        let (slower, blocked) = slowed(forward, [0.525, far], keep);
        assert!((slower.linear[0] - 0.25).abs() < 1e-9 && blocked.is_none());
        let (stopped, blocked) = slowed(forward, [0.2, far], keep);
        assert_eq!(stopped.linear[0], 0.0);
        assert_eq!(stopped.angular[2], 0.4);
        assert_eq!(blocked, Some(Blocked::Ahead));
        // It may back away, unless something is close behind too.
        let back = Twist {
            linear: [-0.5, 0.0, 0.0],
            ..forward
        };
        assert_eq!(slowed(back, [0.0, far], keep), (back, None));
        let (stopped, blocked) = slowed(back, [far, 0.2], keep);
        assert_eq!((stopped.linear[0], blocked), (0.0, Some(Blocked::Behind)));
        // Turning on the spot and going sideways always work.
        let turn = Twist {
            linear: [0.0, 0.3, 0.0],
            ..forward
        };
        assert_eq!(slowed(turn, [0.0; 2], keep), (turn, None));
    }

    #[test]
    fn nothing_slows_when_it_keeps_no_distance() {
        let forward = Twist {
            linear: [0.5, 0.0, 0.0],
            angular: [0.0; 3],
        };
        for keep in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert_eq!(slowed(forward, [0.0; 2], keep), (forward, None));
        }
    }

    #[test]
    fn a_robot_file_keeps_no_distance_unless_it_says_so() {
        let text = "name = \"r\"\n[type.mobile]\ndrive = \"differential\"\n\
                    size = [0.6, 0.4, 0.3]\nmass = 40.0\nwheel_radius = 0.08\ntrack = 0.36\n\
                    max_speed = 1.0\nmax_accel = 1.0\nmax_turn = 1.0\n";
        let cfg = RobotConfig::parse(text).unwrap();
        assert_eq!(cfg.keep_clear(), 0.0);
        let near = format!("{text}keep_clear = 0.35\n");
        assert_eq!(RobotConfig::parse(&near).unwrap().keep_clear(), 0.35);
        let far = RobotConfig::parse(&format!("{text}keep_clear = 6.0\n"));
        assert!(far.is_err_and(|e| format!("{e:#}").contains("keep_clear")));
    }
}
