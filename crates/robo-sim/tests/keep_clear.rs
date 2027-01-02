//! A robot whose `keep_clear` is on slows down for what its laser scanner
//! sees close ahead, as its driver slows the real one down.

use robo_msgs::{Command, RobotConfig, Twist};
use robo_sim::{STEPS_PER_SECOND, Scene, Simulation};

/// The AMR, 0.7 m long, with a lidar in its middle that has no noise, kept
/// `keep` metres clear.
fn rover(keep: f64) -> RobotConfig {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let amr = std::fs::read_to_string(format!("{root}/robots/amr.toml")).unwrap();
    let amr = amr.replace("\r\n", "\n");
    let amr = amr.replace("noise = 0.01", "noise = 0.0");
    // Its file ends in its `[type.mobile]`.
    RobotConfig::parse(&format!("{amr}\nkeep_clear = {keep:?}\n")).unwrap()
}

/// How far the front of a robot made from `cfg` stops from a wall 3 m ahead
/// of its middle, driven straight at it at 0.5 m/s for 10 seconds.
fn stops_from_wall(cfg: &RobotConfig) -> f64 {
    let wall = "[[box]]\npos = [3.1, 0.0, 0.5]\nsize = [0.2, 2.0, 1.0]\n";
    let scene = format!("name = \"Hall\"\nfloor = [20.0, 20.0]\n{wall}");
    let mut sim = Simulation::new(cfg, &Scene::parse(&scene).unwrap()).unwrap();
    let cmd = Command::Velocity(Twist {
        linear: [0.5, 0.0, 0.0],
        angular: [0.0; 3],
    });
    for _ in 0..10 * STEPS_PER_SECOND {
        sim.command(&cmd).unwrap();
        sim.step();
    }
    3.0 - (sim.pose_of(0).position[0] + 0.35)
}

/// Kept 0.35 m clear, it slows down from 0.7 m before the wall and stops
/// about 0.35 m before it, however often its scans come; without, it drives
/// up to the wall.
#[test]
fn a_robot_that_keeps_clear_stops_before_the_wall() {
    let kept = stops_from_wall(&rover(0.35));
    assert!((0.3..0.5).contains(&kept), "{kept}");
    let plain = stops_from_wall(&rover(0.0));
    assert!(plain < 0.1, "{plain}");
}
