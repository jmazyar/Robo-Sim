//! Brain and robot in separate sessions, talking over a real TCP connection.

use robo_brain::{State, make_brain};
use robo_link::{Address, RobotLink, ToBrain, ToRobot};
use robo_msgs::{Pose, RobotConfig};
use robo_sim::{Scene, Simulation};
use std::time::{Duration, Instant};

#[test]
fn a_mission_over_tcp_with_a_digital_twin() {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
    let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
    let at = Some("tcp/127.0.0.1:17447".to_string());
    let ns = || "robot1".to_string();
    let to_brain = ToBrain::connect(
        &cfg,
        &Address {
            listen: at.clone(),
            connect: None,
            namespace: ns(),
        },
    )
    .unwrap();
    let mut to_robot = ToRobot::connect(
        &cfg,
        &Address {
            connect: at,
            listen: None,
            namespace: ns(),
        },
    )
    .unwrap();

    let mut robot = Simulation::new(&cfg, &scene).unwrap();
    let mut twin = Simulation::new(&cfg, &scene).unwrap();
    let mut brain = make_brain(&cfg).unwrap();
    brain.set_goal(Pose::at([2.0, 1.0, 0.0]));
    let start = Instant::now();
    let mut ticks = 0;
    while brain.state() != State::Reached {
        assert!(
            start.elapsed() < Duration::from_secs(30),
            "ended {:?}",
            brain.state()
        );
        for _ in 0..12 {
            if let Some(cmd) = to_brain.command() {
                robot.command(&cmd).unwrap();
            }
            if let Some(s) = robot.step() {
                to_brain.send(&s).unwrap();
            }
        }
        std::thread::sleep(Duration::from_millis(15));
        let sensors = to_robot.sensors();
        twin.mirror(&sensors);
        ticks += 1;
        let now = ticks as f64 * 0.05;
        brain.sense(&sensors, now);
        if let Some(cmd) = brain.think(now) {
            to_robot.send(&cmd).unwrap();
        }
    }
    let [x, y, _] = robot.truth().pose.position;
    assert!((x - 2.0).hypot(y - 1.0) < 0.15, "{x} {y}");
    let [tx, ty, _] = twin.truth().pose.position;
    assert!(
        (x - tx).hypot(y - ty) < 0.1,
        "the twin is at {tx} {ty}, the robot at {x} {y}"
    );
}
