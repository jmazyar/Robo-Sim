//! A pose saved while the simulation runs is known at once: the arm goes to
//! it without a new runner.

use robo_brain::State;
use robo_msgs::{RobotConfig, Step, Words};
use robo_sim::{Runner, STEPS_PER_SECOND, Scene};

fn scene() -> Scene {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let mut scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
    scene.start = [0.0, 0.0, 0.0];
    scene
}

fn robot(name: &str) -> RobotConfig {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    RobotConfig::load(format!("{root}/robots/{name}.toml")).unwrap()
}

/// Runs the steps until all are done or one failed, for at most `timeout`
/// simulated seconds.
fn run_steps(run: &mut Runner, steps: Vec<Step>, timeout: f64) {
    run.lead.goals = steps.into();
    let end = run.sim.time() + timeout;
    while run.sim.time() < end {
        run.step().unwrap();
        if run.lead.failed.is_some() || (run.lead.goals.is_empty() && run.done()) {
            return;
        }
    }
    panic!("not done in time: {:?}", run.lead.goal);
}

/// The arm's joints now, once the runner has measured them.
fn joints(run: &mut Runner) -> Vec<f64> {
    let names: Vec<String> = (1..=6).map(|i| format!("joint_{i}")).collect();
    for _ in 0..STEPS_PER_SECOND {
        let Some(seen) = run.step().unwrap().and_then(|s| s.joints) else {
            continue;
        };
        if let Some(q) = seen.positions_of(names.iter().map(String::as_str)) {
            return q;
        }
    }
    panic!("no joint states within a second");
}

#[test]
fn a_pose_added_while_running_is_known_at_once() {
    let up = Words::new("up").unwrap();
    let cfg = robot("arm6");
    let home = cfg.arm().expect("an arm").home.clone();
    let mut run = Runner::new(&cfg, &scene()).unwrap();
    run_steps(&mut run, vec![Step::Pose(up)], 10.0);
    assert!(run.lead.failed.is_some(), "the arm knows no 'up' yet");
    run.lead.failed = None;
    let pose = [0.8, 0.5, 1.4, 0.0, 1.2, 0.0];
    assert_eq!(run.add_pose("up", &pose), Ok(()));
    run_steps(&mut run, vec![Step::Pose(up)], 30.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let state = run.lead.brain.state();
    assert_eq!(state, State::Reached, "{:?}", run.lead.brain.reason());
    let q = joints(&mut run);
    for (a, b) in q.iter().zip(&pose) {
        assert!((a - b).abs() < 0.02, "the joints are {q:?}, not {pose:?}");
    }
    // Saved again, the pose takes the place of the old one.
    assert_eq!(run.add_pose("up", &home), Ok(()));
    run_steps(&mut run, vec![Step::Pose(up)], 30.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let q = joints(&mut run);
    for (a, b) in q.iter().zip(&home) {
        assert!((a - b).abs() < 0.02, "the joints are {q:?}, not {home:?}");
    }
    // Poses with as many angles as joints, and never "home".
    assert!(run.add_pose("short", &[0.1]).is_err());
    assert!(run.add_pose("home", &pose).is_err());
    let mut wheeled = Runner::new(&robot("amr"), &scene()).unwrap();
    let no_arm = wheeled.add_pose("up", &pose);
    assert_eq!(no_arm, Err("This robot has no arm.".to_owned()));
}
