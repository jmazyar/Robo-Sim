//! Steps that the runner does by itself, rather than the brain: waiting,
//! saying something and looking around for a thing.

use robo_msgs::{RobotConfig, Step, ToolName, Words};
use robo_sim::scene::{BoxItem, Surface};
use robo_sim::suite::{Goal, Pass, Suite, Vary};
use robo_sim::{Faults, Runner, Scene};
use std::path::PathBuf;

fn load(robot: &str, scene: &str) -> (RobotConfig, Scene) {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    (
        RobotConfig::load(format!("{root}/robots/{robot}.toml")).unwrap(),
        Scene::load(format!("{root}/scenes/{scene}.toml")).unwrap(),
    )
}

/// An AMR at the middle of an empty room, facing along x, with a crate 2 m
/// behind it.
fn amr_and_crate() -> (RobotConfig, Scene) {
    let (cfg, mut scene) = load("amr", "empty");
    scene.start = [0.0, 0.0, 0.0];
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

/// It waits as long as it was told, standing still, and what it says is kept
/// for the app.
#[test]
fn waits_and_says() {
    let (cfg, scene) = amr_and_crate();
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let steps = vec![Step::Say(words("hello")), Step::Wait(2.0)];
    run_steps(&mut run, steps, 10.0);
    // It starts after half a second.
    let time = run.sim.time();
    assert!((2.5..2.7).contains(&time), "done after {time} s");
    assert_eq!(run.lead.said, [words("hello")]);
    assert!(run.lead.failed.is_none());
    let [x, y, _] = run.sim.truth().pose.position;
    assert!(x.hypot(y) < 0.05, "it moved to {x} {y}");
}

/// It turns until its camera sees the crate behind it, and fails with a reason
/// when nothing has the name.
#[test]
fn finds_what_is_there() {
    let (cfg, scene) = amr_and_crate();
    let mut run = Runner::new(&cfg, &scene).unwrap();
    run_steps(&mut run, vec![Step::Find(words("a crate"))], 30.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let turned = run.sim.truth().pose.yaw().abs();
    assert!(turned > 1.5, "turned only {turned} rad");

    let mut run = Runner::new(&cfg, &scene).unwrap();
    run_steps(&mut run, vec![Step::Find(words("piano"))], 40.0);
    assert_eq!(run.lead.failed.as_deref(), Some("found no 'piano'"));
}

/// Test suites take `{ wait = 2.0 }`, `{ say = "hello" }` and
/// `{ find = "crate" }`, and fail on what is not found.
#[test]
fn suites_wait_say_and_find() {
    let goal = |text: &str| toml::from_str::<Goal>(text).unwrap();
    let goals = vec![
        goal("say = \"hello\""),
        goal("wait = 1.0"),
        goal("find = \"crate\""),
    ];
    assert!(matches!(goals[1], Goal::Wait { .. }));
    let (cfg, scene) = amr_and_crate();
    let suite = Suite {
        name: "Look around".into(),
        robot: PathBuf::new(),
        scene: PathBuf::new(),
        runs: 1,
        goals,
        vary: Vary::default(),
        faults: Faults::default(),
        pass: Pass::default(),
        expect: Vec::new(),
        others: Vec::new(),
    };
    let out = suite.run(&cfg, &scene, 1).unwrap();
    assert!(out.success, "{:?}", out.problem);
    let wrong = Suite {
        goals: vec![goal("find = \"piano\"")],
        ..suite
    };
    let out = wrong.run(&cfg, &scene, 1).unwrap();
    assert_eq!(out.problem.as_deref(), Some("goal 1: found no 'piano'"));
}

/// A step for an arm fails at once on a robot without one, and so does one
/// that the arm cannot do, rather than wait for ever. The steps after it are
/// dropped.
#[test]
fn arm_steps_that_cannot_be_done_fail() {
    let (cfg, scene) = amr_and_crate();
    let mut run = Runner::new(&cfg, &scene).unwrap();
    run_steps(&mut run, vec![Step::Grip(true), Step::Wait(1.0)], 10.0);
    assert_eq!(run.lead.failed.as_deref(), Some("this robot has no arm"));
    assert!(run.lead.goals.is_empty());

    let (cfg, scene) = load("arm6", "workcell");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let laser = Step::UseTool(ToolName::new("laser").unwrap());
    run_steps(&mut run, vec![laser, Step::Wait(1.0)], 10.0);
    let why = run.lead.failed.take().unwrap_or_default();
    assert!(why.starts_with("this arm has no tool 'laser'"), "{why}");
}
