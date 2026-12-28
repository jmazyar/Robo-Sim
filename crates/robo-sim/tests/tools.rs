//! Tools on an arm: suction cups, magnets and pens, with real physics and the
//! brain that also runs on the robot.

use nalgebra::Vector3;
use robo_brain::{State, kinematics::Chain};
use robo_msgs::{Pose, RobotConfig, RobotKind, Step, ToolName};
use robo_sim::suite::{Goal, Hand, Suite};
use robo_sim::{Runner, Scene, Simulation};

fn load(robot: &str, scene: &str) -> (RobotConfig, Scene) {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    (
        RobotConfig::load(format!("{root}/robots/{robot}.toml")).unwrap(),
        Scene::load(format!("{root}/scenes/{scene}.toml")).unwrap(),
    )
}

/// The tool pointing straight down at `p`.
fn down(p: [f64; 3]) -> Pose {
    Pose {
        position: p,
        orientation: [0.0, 1.0, 0.0, 0.0],
    }
}

fn tool(name: &str) -> Step {
    Step::UseTool(ToolName::new(name).unwrap())
}

/// Runs the steps of a mission until all are done.
fn run_steps(run: &mut Runner, steps: Vec<Step>, timeout: f64) {
    run.lead.goals = steps.into();
    let end = run.sim.time() + timeout;
    while run.sim.time() < end {
        run.step().unwrap();
        let lead = &run.lead;
        if lead.goals.is_empty() && lead.goal.is_some() && lead.brain.state() == State::Reached {
            return;
        }
    }
    panic!(
        "not done in time: {:?} {:?} at {:?}, {} steps left",
        run.lead.brain.state(),
        run.lead.brain.reason(),
        run.lead.goal,
        run.lead.goals.len()
    );
}

fn distance(a: [f32; 3], b: [f32; 3]) -> f32 {
    a.iter()
        .zip(b)
        .map(|(a, b)| (a - b).powi(2))
        .sum::<f32>()
        .sqrt()
}

/// The scene's things come first: the floor, the table, then the red cube and
/// the green one.
fn cube(sim: &Simulation, i: usize) -> [f64; 3] {
    sim.poses()[i].0.map(f64::from)
}

const RED: usize = 2;
const GREEN: usize = 3;

/// Lowers the tool onto `p`, turns it on, and lifts it 15 cm.
fn pick(p: [f64; 3]) -> Vec<Step> {
    let above = [p[0], p[1], p[2] + 0.15];
    vec![
        Step::Go(down(above)),
        Step::Line(down(p)),
        Step::Grip(true),
        Step::Line(down(above)),
    ]
}

#[test]
fn a_suction_cup_takes_a_box_from_above_but_not_from_the_side() {
    let (cfg, scene) = load("arm6", "workcell");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let start = cube(&run.sim, RED);
    run_steps(&mut run, vec![tool("suction")], 10.0);
    assert_eq!(run.sim.tool().unwrap().tool.name, "suction");
    // Beside the cube, 2 cm from its side.
    let mut steps = pick([start[0] + 0.05, start[1], start[2]]);
    steps.push(Step::Grip(false));
    run_steps(&mut run, steps, 60.0);
    let now = cube(&run.sim, RED);
    assert!(
        (now[2] - start[2]).abs() < 0.01,
        "it took the cube: {now:?}"
    );
    // Just above its top, which is 3 cm above its middle.
    run_steps(&mut run, pick([start[0], start[1], start[2] + 0.035]), 60.0);
    let now = cube(&run.sim, RED);
    assert!(now[2] > start[2] + 0.1, "the cube stayed at {now:?}");
}

#[test]
fn a_suction_cup_does_not_lift_more_than_its_payload() {
    let (mut cfg, scene) = load("arm6", "workcell");
    if let RobotKind::Arm(a) = &mut cfg.kind {
        let suction = a.listed_tools.iter_mut().find(|t| t.name == "suction");
        suction.unwrap().payload = Some(0.1);
    }
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let start = cube(&run.sim, RED);
    let mut steps = vec![tool("suction")];
    steps.extend(pick([start[0], start[1], start[2] + 0.035]));
    run_steps(&mut run, steps, 60.0);
    let now = cube(&run.sim, RED);
    assert!(
        (now[2] - start[2]).abs() < 0.01,
        "it took the cube: {now:?}"
    );
    let note = run.sim.tool().and_then(|t| t.note).unwrap_or_default();
    assert!(note.contains("0.2 kg"), "{note}");
}

#[test]
fn a_magnet_takes_only_metal() {
    let (cfg, mut scene) = load("arm6", "workcell");
    scene.boxes[2].metal = true;
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let (red, green) = (cube(&run.sim, RED), cube(&run.sim, GREEN));
    let mut steps = vec![tool("magnet")];
    steps.extend(pick([red[0], red[1], red[2] + 0.035]));
    steps.push(Step::Grip(false));
    steps.extend(pick([green[0], green[1], green[2] + 0.035]));
    run_steps(&mut run, steps, 90.0);
    let (red_now, green_now) = (cube(&run.sim, RED), cube(&run.sim, GREEN));
    assert!(
        (red_now[2] - red[2]).abs() < 0.01,
        "it took plastic: {red_now:?}"
    );
    assert!(
        green_now[2] > green[2] + 0.1,
        "the metal stayed: {green_now:?}"
    );
}

#[test]
fn a_pen_draws_on_the_table() {
    let (cfg, scene) = load("arm6", "workcell");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    // The table's top is 10 cm high. Out where the arm is stretched, as
    // nearer the base the pen's length folds it onto itself.
    let (from, to) = ([0.6, -0.05, 0.102], [0.6, 0.1, 0.102]);
    let steps = vec![
        tool("pen"),
        Step::Go(down([from[0], from[1], 0.2])),
        Step::Line(down(from)),
        Step::Grip(true),
        Step::Line(down(to)),
        Step::Grip(false),
        Step::Line(down([to[0], to[1], 0.2])),
    ];
    run_steps(&mut run, steps, 60.0);
    let drawn = run.sim.drawn();
    assert!(!drawn.is_empty(), "nothing was drawn");
    let length: f32 = drawn.iter().map(|s| distance(s.from, s.to)).sum();
    assert!((length - 0.15).abs() < 0.03, "the line is {length} m long");
    for s in drawn {
        assert!((s.to[2] - 0.1).abs() < 0.002, "{s:?} is not on the table");
    }
    // Nothing more once it is off and lifted.
    let count = drawn.len();
    run_steps(&mut run, vec![Step::Go(down([0.4, 0.0, 0.3]))], 30.0);
    assert_eq!(run.sim.drawn().len(), count);
}

#[test]
fn goals_are_for_the_tool_fitted_now() {
    let (cfg, scene) = load("arm6", "workcell");
    let RobotKind::Arm(arm) = &cfg.kind else {
        panic!("not an arm");
    };
    let mut chain = Chain::of(arm).unwrap();
    let before = chain.tool(&arm.home);
    chain.set_tool(&arm.tool("pen").unwrap());
    let after = chain.tool(&arm.home);
    // The pen's tip is 4 cm further out than the gripper's.
    let out = before.rotation * Vector3::z() * 0.04;
    let moved = after.translation.vector - before.translation.vector;
    assert!((moved - out).norm() < 1e-9, "{moved:?}");
    // The tool link stays where it was, 8 cm behind the pen's tip.
    let link = chain.tool_link(&arm.home).translation.vector;
    let back = after.translation.vector - link;
    assert!((back - out * 2.0).norm() < 1e-9, "{back:?}");
    // In the simulation too: the pen's tip goes where it is told.
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let goal = [0.4, 0.1, 0.3];
    run_steps(&mut run, vec![tool("pen"), Step::Go(down(goal))], 30.0);
    let shown = run.sim.tool().unwrap();
    assert_eq!((shown.tool.name.as_str(), shown.on), ("pen", false));
    // The tool link is 8 cm above the tip.
    let link = shown.link.0.map(f64::from);
    let tip = [link[0], link[1], link[2] - 0.08];
    let off = (0..3).map(|k| (tip[k] - goal[k]).abs()).fold(0.0, f64::max);
    assert!(off < 0.01, "the tip is at {tip:?}");
}

#[test]
fn a_suite_can_change_tools() {
    let text = "name = \"Draw\"\nrobot = \"arm6.toml\"\nscene = \"workcell.toml\"\n\
                goals = [{ tool = \"pen\" }, \"on\", \"off\", \"close\"]\n";
    let suite: Suite = toml::from_str(text).unwrap();
    let steps: Vec<Step> = suite.goals.iter().map(Goal::step).collect();
    assert_eq!(steps[0], tool("pen"));
    let on_off = [Step::Grip(true), Step::Grip(false), Step::Grip(true)];
    assert_eq!(steps[1..], on_off);
    assert!(matches!(suite.goals[3], Goal::Hand(Hand::Close)));
    // Every step is done before the next.
    let (cfg, scene) = load("arm6", "workcell");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    run_steps(&mut run, steps, 30.0);
    assert_eq!(run.lead.brain.tool().map(|t| t.on), Some(true));
}
