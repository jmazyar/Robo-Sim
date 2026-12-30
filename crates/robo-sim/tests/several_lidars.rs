//! A robot with several laser scanners: each one scans from where it sits,
//! and the brain maps with all of them.

use robo_brain::make_brain;
use robo_msgs::{RobotConfig, Sensors};
use robo_sim::scene::{BoxItem, Surface};
use robo_sim::{STEPS_PER_SECOND, Scene, Simulation};

/// A robot with a scanner at the front, which looks ahead, and one at the
/// back, which looks all around.
const ROBOT: &str = "name = \"Two scanners\"\n[type.mobile]\ndrive = \"differential\"\n\
    size = [0.7, 0.5, 0.25]\nmass = 45.0\nwheel_radius = 0.09\ntrack = 0.44\n\
    max_speed = 1.2\nmax_accel = 0.8\nmax_turn = 1.5\n\
    [[type.mobile.lidar]]\nname = \"front\"\nposition = [0.3, 0.0, 0.3]\nrays = 181\n\
    min_range = 0.15\nrange = 8.0\nfov = 180.0\n\
    [[type.mobile.lidar]]\nname = \"back\"\nposition = [-0.3, 0.0, 0.3]\nrays = 360\n\
    min_range = 0.15\nrange = 8.0\n";

/// An empty floor with a wall 2 m behind the robot.
fn scene() -> Scene {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let mut scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
    scene.start = [0.0, 0.0, 0.0];
    scene.boxes = vec![BoxItem {
        pos: [-2.0, 0.0, 1.0],
        size: [0.1, 3.0, 2.0],
        yaw: 0.0,
        pitch: 0.0,
        surface: Surface::Plain,
        mass: None,
        metal: false,
        color: None,
        name: None,
        walk_to: None,
        speed: 1.0,
        walked: 0.0,
    }];
    scene
}

#[test]
fn each_scanner_scans_from_where_it_sits() {
    let cfg = RobotConfig::parse(ROBOT).unwrap();
    let mut sim = Simulation::new(&cfg, &scene()).unwrap();
    let mut seen = Sensors::default();
    for _ in 0..STEPS_PER_SECOND {
        if let Some(s) = sim.step() {
            seen.update(s);
        }
    }
    let front = seen.scan.expect("a scan from the front");
    assert_eq!(front.ranges.len(), 181);
    // It looks ahead, where there is nothing.
    assert!(front.ranges.iter().all(|r| r.is_infinite()));
    let back = &seen.scans["back"];
    assert_eq!(back.header.frame_id, "laser_back");
    assert_eq!(back.ranges.len(), 360);
    // Its first ray looks straight back: the wall's near side is 1.95 m
    // behind the robot's middle, and 1.65 m behind the scanner.
    let behind = back.ranges[0];
    assert!((1.55..1.75).contains(&behind), "behind: {behind} m");
    assert!(back.ranges[180].is_infinite());
}

#[test]
fn the_brain_maps_what_only_the_back_scanner_sees() {
    let cfg = RobotConfig::parse(ROBOT).unwrap();
    let mut sim = Simulation::new(&cfg, &scene()).unwrap();
    let mut brain = make_brain(&cfg).unwrap();
    for _ in 0..STEPS_PER_SECOND {
        if let Some(s) = sim.step() {
            brain.sense(&s, sim.time());
        }
    }
    let map = brain.map().expect("a map");
    let wall = |[x, y]: [f64; 2]| (x + 1.95).abs() < 0.15 && y.abs() < 1.0;
    assert!(map.occupied().any(wall));
    // The front one sees nothing ahead.
    assert!(map.occupied().all(|[x, _]| x < 0.0));
}
