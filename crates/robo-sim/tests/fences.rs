//! The edges of the scene: fences that no sensor sees keep the robot on the
//! floor, and a robot that still leaves it goes back to its start.

use robo_msgs::{Command, RobotConfig, Twist};
use robo_sim::{STEPS_PER_SECOND, Scene, Simulation};

/// The AMR on the empty floor, 20 m square, 2 m from its edge at x = 10,
/// facing it.
fn near_the_edge() -> Simulation {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
    let mut scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
    scene.start = [8.0, 0.0, 0.0];
    Simulation::new(&cfg, &scene).unwrap()
}

fn position(sim: &Simulation) -> [f64; 3] {
    sim.truth().pose.position
}

/// A robot that drives at its top speed toward the edge stops at it.
#[test]
fn a_robot_stops_at_the_edge_of_the_floor() {
    let mut sim = near_the_edge();
    // The AMR's top speed is 1.2 m/s.
    let ahead = Command::Velocity(Twist {
        linear: [1.2, 0.0, 0.0],
        ..Twist::default()
    });
    for _ in 0..6 * STEPS_PER_SECOND {
        sim.command(&ahead).unwrap();
        sim.step();
    }
    assert!(!sim.take_rescued(), "the fence held it");
    let truth = sim.truth();
    let [x, y, z] = truth.pose.position;
    // If it stops short: which way it faces, and how fast it goes.
    let [.., qz, qw] = truth.pose.orientation;
    let (heading, speed) = (2.0 * qz.atan2(qw), truth.twist.linear[0]);
    assert!(
        x > 9.0,
        "it drove: {x}, {y}, {z}, faces {heading} rad, goes {speed} m/s"
    );
    assert!(x < 10.0 && y.abs() < 10.0, "on the floor: {x}, {y}");
    assert!(z > -0.1, "not fallen: z = {z}");
}

/// The laser scanner does not see the fences: on an empty floor it sees
/// nothing at all, even 2 m from the edge.
#[test]
fn lasers_do_not_see_the_fences() {
    let mut sim = near_the_edge();
    let scan = (0..STEPS_PER_SECOND)
        .find_map(|_| sim.step().and_then(|s| s.scan))
        .expect("a scan within a second");
    let seen: Vec<f32> = (scan.ranges.iter().copied())
        .filter(|r| r.is_finite())
        .collect();
    assert!(seen.is_empty(), "saw {seen:?}");
}

/// A robot put down past the edge falls, and goes back to its start, once.
#[test]
fn a_robot_that_left_the_scene_goes_back_to_its_start() {
    let mut sim = near_the_edge();
    sim.step();
    sim.carry([5.0, 0.0], 0.0);
    for _ in 0..STEPS_PER_SECOND {
        sim.step();
    }
    assert!(sim.take_rescued(), "it was put back");
    assert!(!sim.take_rescued(), "it is told once");
    let [x, y, z] = position(&sim);
    let away = (x - 8.0).hypot(y);
    assert!(away < 0.1, "at its start: {x}, {y}");
    assert!(z > -0.1, "on the floor: z = {z}");
}
