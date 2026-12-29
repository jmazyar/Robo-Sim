//! A robot's 3D model takes a body pose with a name, and a robot goes to
//! what it found and faces it.

use robo_msgs::{RobotConfig, Step, Words};
use robo_sim::scene::{BoxItem, Surface};
use robo_sim::suite::Goal;
use robo_sim::{BodyJoint, Runner, STEPS_PER_SECOND, Scene};
use std::f64::consts::PI;

fn root() -> &'static str {
    concat!(env!("CARGO_MANIFEST_DIR"), "/../..")
}

fn load(robot: &str, scene: &str) -> (RobotConfig, Scene) {
    let root = root();
    (
        RobotConfig::load(format!("{root}/robots/{robot}.toml")).unwrap(),
        Scene::load(format!("{root}/scenes/{scene}.toml")).unwrap(),
    )
}

/// An empty room, with the robot at its middle facing along x.
fn empty() -> Scene {
    let (_, mut scene) = load("amr", "empty");
    scene.start = [0.0, 0.0, 0.0];
    scene
}

/// A walking robot whose 3D model is the six-joint arm's, with a body pose
/// "wave".
fn puppet() -> RobotConfig {
    let root = root();
    let text = format!(
        "name = \"Puppet\"\n[type.legged]\nsize = [0.7, 0.31, 0.4]\nmass = 15.0\n\
         max_speed = 1.5\nmax_accel = 1.0\nmax_turn = 1.5\n\
         [type.legged.lidar]\nposition = [0.2, 0.0, 0.3]\nrays = 360\n\
         min_range = 0.1\nrange = 12.0\n\
         [type.legged.skin]\nmodel = \"{root}/robots/arm6.urdf\"\n\
         [type.legged.skin.poses.wave]\njoint_2 = 1.0\njoint_3 = -0.5\n"
    );
    RobotConfig::parse(&text).unwrap()
}

/// An AMR at the middle of an empty room, facing along x, with a crate 2 m
/// behind it.
fn amr_and_crate() -> (RobotConfig, Scene) {
    let (cfg, _) = load("amr", "empty");
    let mut scene = empty();
    scene.boxes.push(BoxItem {
        pos: [-2.0, 0.0, 0.25],
        size: [0.5, 0.5, 0.5],
        yaw: 0.0,
        pitch: 0.0,
        surface: Surface::Plain,
        mass: None,
        metal: false,
        color: None,
        name: Some("Crate".into()),
        walk_to: None,
        speed: 1.0,
        walked: 0.0,
    });
    (cfg, scene)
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

fn joint(run: &Runner, name: &str) -> BodyJoint {
    let joints = run.sim.body_joints_of(0);
    let found = joints.into_iter().find(|j| j.name == name);
    found.unwrap_or_else(|| panic!("no joint {name}"))
}

/// The model's joints go to the body pose in about 0.8 s, and stay there;
/// joints that the pose leaves out stay at rest.
#[test]
fn a_body_pose_turns_the_models_joints() {
    let mut run = Runner::new(&puppet(), &empty()).unwrap();
    let joints = run.sim.body_joints_of(0);
    for name in ["joint_1", "joint_2", "joint_6", "finger_left_joint"] {
        assert!(joints.iter().any(|j| j.name == name), "no {name}");
    }
    assert!(joints.iter().all(|j| j.angle.abs() < 1e-9));
    let shoulder = joint(&run, "joint_2");
    assert_eq!(shoulder.limits, Some([-2.2, 2.2]));
    let [x, y, z] = shoulder.axis;
    assert!((x * x + y * y + z * z - 1.0).abs() < 1e-4);

    run_steps(&mut run, vec![Step::Body(words("wave"))], 5.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    // The steps start after half a second.
    let time = run.sim.time();
    assert!((1.2..1.5).contains(&time), "done after {time} s");
    assert!((joint(&run, "joint_2").angle - 1.0).abs() < 1e-9);
    assert!((joint(&run, "joint_3").angle + 0.5).abs() < 1e-9);
    assert!(joint(&run, "joint_1").angle.abs() < 1e-9);
    let held = run.sim.held_body_of(0);
    assert_eq!(held.get("joint_2"), Some(&1.0));
    assert_eq!(held.len(), 2);

    // Back to rest.
    run.sim.hold_body_of(0, None);
    assert!(run.sim.held_body_of(0).is_empty());
    for _ in 0..STEPS_PER_SECOND {
        run.step().unwrap();
    }
    assert!(joint(&run, "joint_2").angle.abs() < 1e-9);
}

/// A wheeled robot with a 3D model takes body poses too: any robot with
/// moving joints in its model can.
#[test]
fn a_wheeled_robot_takes_a_body_pose_too() {
    let (mut cfg, _) = load("amr", "empty");
    let skin = cfg.skin_mut().unwrap();
    skin.model = Some(format!("{}/robots/arm6.urdf", root()).into());
    let wave = [("joint_4".to_owned(), 0.6)].into_iter().collect();
    skin.poses.insert("wave".into(), wave);
    let mut run = Runner::new(&cfg, &empty()).unwrap();
    assert!(!run.sim.body_joints_of(0).is_empty());
    run_steps(&mut run, vec![Step::Body(words("wave"))], 5.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    assert!((joint(&run, "joint_4").angle - 0.6).abs() < 1e-9);
}

/// A body pose that the model does not have, a robot without a model, and an
/// arm fail with a reason.
#[test]
fn body_poses_that_cannot_be_taken_fail() {
    let mut run = Runner::new(&puppet(), &empty()).unwrap();
    run_steps(&mut run, vec![Step::Body(words("dance"))], 5.0);
    let why = run.lead.failed.as_deref();
    assert_eq!(why, Some("this robot has no body pose named 'dance'"));

    let (cfg, _) = load("amr", "empty");
    let mut run = Runner::new(&cfg, &empty()).unwrap();
    run_steps(&mut run, vec![Step::Body(words("wave"))], 5.0);
    let why = run.lead.failed.as_deref();
    assert_eq!(why, Some("this robot has no 3D model to pose"));
    assert!(run.sim.body_joints_of(0).is_empty());

    let (cfg, scene) = load("arm6", "workcell");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    run_steps(&mut run, vec![Step::Body(words("wave"))], 5.0);
    let why = run.lead.failed.take().unwrap_or_default();
    assert!(why.starts_with("an arm"), "{why}");
    assert!(run.sim.body_joints_of(0).is_empty());
}

/// After it found the crate behind it, it goes to stand in front of it at the
/// distance asked, facing it. What it found is kept.
#[test]
fn goes_to_what_it_found_and_faces_it() {
    let (cfg, scene) = amr_and_crate();
    let mut run = Runner::new(&cfg, &scene).unwrap();
    assert_eq!(run.sim.found_of(0), None);
    run_steps(&mut run, vec![Step::Find(words("crate"))], 30.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let (name, at) = run.sim.found_of(0).unwrap();
    assert_eq!(name, "Crate");
    assert!((at[0] + 2.0).abs() < 1e-3 && at[1].abs() < 1e-3, "{at:?}");

    run_steps(&mut run, vec![Step::Approach(words("crate"), 1.2)], 40.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let pose = run.sim.truth().pose;
    let [x, y, _] = pose.position;
    let far = (x + 2.0).hypot(y);
    assert!(
        (far - 1.2).abs() < 0.2,
        "stopped {far} m from it, at {x} {y}"
    );
    // It faces it: along -x.
    let off = (pose.yaw() - PI).sin().abs();
    assert!(off < 0.2, "heading {}", pose.yaw());
    assert_eq!(run.sim.found_of(0).map(|f| f.0), Some("Crate".into()));
}

/// It cannot go to what its camera does not see, such as the crate behind
/// it, or something that is not there.
#[test]
fn does_not_go_to_what_it_does_not_see() {
    let (cfg, scene) = amr_and_crate();
    let mut run = Runner::new(&cfg, &scene).unwrap();
    run_steps(&mut run, vec![Step::Approach(words("crate"), 1.0)], 5.0);
    let why = run.lead.failed.as_deref();
    assert_eq!(why, Some("does not see 'crate'"));
    let [x, y, _] = run.sim.truth().pose.position;
    assert!(x.hypot(y) < 0.05, "it moved to {x} {y}");
}

/// Test suites take `{ approach = "crate" }`, 1 m away, with a distance of
/// their own, and `{ body = "wave" }`.
#[test]
fn suites_approach_and_pose_the_body() {
    let goal = |text: &str| toml::from_str::<Goal>(text).unwrap();
    let thing = words("crate");
    assert_eq!(
        goal("approach = \"crate\"").step(),
        Step::Approach(thing, 1.0)
    );
    assert_eq!(
        goal("approach = \"crate\"\ndistance = 2.5").step(),
        Step::Approach(thing, 2.5)
    );
    assert_eq!(goal("body = \"wave\"").step(), Step::Body(words("wave")));
}
