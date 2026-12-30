//! Steps for a stop on a route: a walking robot sits and stands up again, an
//! arm goes to a pose with a name, and photos are reported for the app.

use robo_brain::State;
use robo_msgs::{Cameras, Pose, RobotConfig, RobotKind, Step, Twist, Words};
use robo_sim::suite::{Goal, Posture};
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

/// A robot dog with a laser scanner, as big as a Go2.
fn dog() -> RobotConfig {
    let text = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.31, 0.4]\nmass = 15.0\n\
                max_speed = 1.5\nmax_accel = 1.0\nmax_turn = 1.5\n\
                [type.legged.lidar]\nposition = [0.2, 0.0, 0.3]\nrays = 360\n\
                min_range = 0.1\nrange = 12.0\n";
    RobotConfig::parse(text).unwrap()
}

fn words(text: &str) -> Words {
    Words::new(text).unwrap()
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
    panic!(
        "not done in time: {:?}, {} steps left",
        run.lead.goal,
        run.lead.goals.len()
    );
}

fn height(run: &Runner) -> f64 {
    run.sim.truth().pose.position[2]
}

/// It sits down, its body lower, and stands up again.
#[test]
fn a_walking_robot_sits_and_stands() {
    let mut run = Runner::new(&dog(), &scene()).unwrap();
    run_steps(&mut run, vec![Step::Sit], 10.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    assert!(run.sim.sitting());
    // Let the body settle.
    for _ in 0..STEPS_PER_SECOND / 2 {
        run.step().unwrap();
    }
    let low = height(&run);
    assert!(low < -0.1, "its body went down only {low} m");
    // Its box is drawn lower, still on the floor.
    assert!((on_floor(&run) - 0.6).abs() < 0.01);
    run_steps(&mut run, vec![Step::Stand], 10.0);
    for _ in 0..STEPS_PER_SECOND / 2 {
        run.step().unwrap();
    }
    assert!(!run.sim.sitting());
    let up = height(&run);
    assert!(up.abs() < 0.02, "it stands {up} m from where it stood");
    assert!((on_floor(&run) - 1.0).abs() < 0.01);
}

/// How much of its height the dog's box is drawn with, after checking
/// that the box stands on the floor: its middle is half that high.
fn on_floor(run: &Runner) -> f32 {
    let (i, share) = run.sim.squash().expect("a walking robot's box");
    let middle = run.sim.poses()[i].0[2];
    let half = 0.2 * share;
    assert!((middle - half).abs() < 0.01, "its box is at {middle}");
    share
}

/// A Go while it sits stands it up first, and then it walks there.
#[test]
fn a_sitting_robot_stands_up_to_go() {
    let mut run = Runner::new(&dog(), &scene()).unwrap();
    let steps = vec![Step::Sit, Step::Go(Pose::at([1.5, 0.0, 0.0]))];
    run_steps(&mut run, steps, 30.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    assert_eq!(run.lead.brain.state(), State::Reached);
    assert!(!run.sim.sitting());
    let [x, y, _] = run.sim.truth().pose.position;
    assert!((x - 1.5).hypot(y) < 0.3, "it stopped at {x} {y}");
}

/// Driven by hand while it sits, it stands up and walks.
#[test]
fn driving_by_hand_stands_it_up() {
    let mut run = Runner::new(&dog(), &scene()).unwrap();
    run_steps(&mut run, vec![Step::Sit], 10.0);
    run.lead.manual = Some(Twist {
        linear: [0.5, 0.0, 0.0],
        ..Twist::default()
    });
    for _ in 0..4 * STEPS_PER_SECOND {
        run.step().unwrap();
    }
    assert!(!run.sim.sitting());
    let x = run.sim.truth().pose.position[0];
    assert!(x > 0.3, "it walked only {x} m");
}

/// Robots that do not walk go on at once.
#[test]
fn other_robots_go_on_at_once() {
    let mut run = Runner::new(&robot("amr"), &scene()).unwrap();
    run_steps(&mut run, vec![Step::Sit, Step::Stand], 2.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    assert!(!run.sim.sitting());
}

/// Each photo is reported once, for the app to take, and the steps go on.
#[test]
fn photos_are_reported_once() {
    let mut run = Runner::new(&robot("amr"), &scene()).unwrap();
    let steps = vec![Step::Photo(Cameras(1)), Step::Photo(Cameras::all())];
    run_steps(&mut run, steps, 2.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    assert_eq!(run.take_photos(), [Cameras(1), Cameras::all()]);
    assert!(run.take_photos().is_empty());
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

/// Goes to `pose`, a pose that `cfg`'s arm has, and checks that it got there.
fn goes_to(mut cfg: RobotConfig, pose: Vec<f64>) {
    let arm = cfg.arm_mut().expect("an arm");
    arm.poses.insert("up".into(), pose.clone());
    let mut run = Runner::new(&cfg, &scene()).unwrap();
    run_steps(&mut run, vec![Step::Pose(words("up"))], 30.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let state = run.lead.brain.state();
    assert_eq!(state, State::Reached, "{:?}", run.lead.brain.reason());
    let q = joints(&mut run);
    for (a, b) in q.iter().zip(&pose) {
        assert!((a - b).abs() < 0.02, "the joints are {q:?}, not {pose:?}");
    }
    // And home again.
    run_steps(&mut run, vec![Step::Pose(words("home"))], 30.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    assert_eq!(run.lead.brain.state(), State::Reached);
}

#[test]
fn an_arm_goes_to_a_pose_by_name() {
    goes_to(robot("arm6"), vec![0.8, 0.5, 1.4, 0.0, 1.2, 0.0]);
}

#[test]
fn a_carried_arm_goes_to_a_pose_by_name() {
    let cfg = robot("amr_arm");
    assert!(matches!(cfg.kind, RobotKind::Mobile(_)));
    goes_to(cfg, vec![0.5, -0.3, 2.4, 0.0, 1.0, 1.0]);
}

/// A name that the arm does not know ends the steps, with the poses there
/// are; a robot without an arm has none.
#[test]
fn unknown_poses_fail_with_a_reason() {
    let mut run = Runner::new(&robot("arm6"), &scene()).unwrap();
    run_steps(&mut run, vec![Step::Pose(words("dance")), Step::Sit], 10.0);
    let why = run.lead.failed.as_deref();
    assert_eq!(why, Some("this arm has no pose 'dance', only home, stow"));
    assert!(run.lead.goals.is_empty());
    let mut run = Runner::new(&robot("amr"), &scene()).unwrap();
    run_steps(&mut run, vec![Step::Pose(words("home"))], 10.0);
    assert_eq!(run.lead.failed.as_deref(), Some("this robot has no arm"));
}

/// Test suites take "sit", "stand" and `{ pose = "up" }`.
#[test]
fn suites_sit_stand_and_pose() {
    #[derive(serde::Deserialize)]
    struct Goals {
        goals: Vec<Goal>,
    }
    let text = "goals = [\"sit\", \"stand\", { pose = \"up\" }, \"close\"]";
    let goals = toml::from_str::<Goals>(text).unwrap().goals;
    assert!(matches!(goals[0], Goal::Posture(Posture::Sit)));
    assert_eq!(goals[1].step(), Step::Stand);
    assert_eq!(goals[2].step(), Step::Pose(words("up")));
    assert_eq!(goals[3].step(), Step::Grip(true));
}
