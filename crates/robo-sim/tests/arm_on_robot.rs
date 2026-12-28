//! Robots that carry an arm: the arm rides along when the robot drives,
//! reaches for points in the world while the robot stands still, and carries
//! a camera that moves with it.

use robo_brain::State;
use robo_msgs::{
    Camera, Command, JointTrajectory, JointTrajectoryPoint, Pose, RobotConfig, RobotKind, Step,
    Time, Twist,
};
use robo_sim::{Runner, STEPS_PER_SECOND, Scene, Simulation};

/// The AMR with the 6-axis arm, and the empty floor.
fn load() -> (RobotConfig, Scene) {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    (
        RobotConfig::load(format!("{root}/robots/amr_arm.toml")).unwrap(),
        Scene::load(format!("{root}/scenes/empty.toml")).unwrap(),
    )
}

fn simulation() -> Simulation {
    let (cfg, scene) = load();
    Simulation::new(&cfg, &scene).unwrap()
}

fn run_for(sim: &mut Simulation, seconds: f64) {
    for _ in 0..(seconds * f64::from(STEPS_PER_SECOND)) as u32 {
        sim.step();
    }
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}

fn tip(sim: &Simulation) -> [f64; 3] {
    sim.tool_point().expect("the robot carries an arm")
}

/// The camera on the arm's tool.
fn hand(cfg: &RobotConfig) -> Camera {
    let named = cfg.cameras().iter().find(|c| c.name == "hand");
    named.expect("a camera called hand").clone()
}

#[test]
fn the_robot_file_loads_with_its_arm() {
    let (cfg, _) = load();
    let arm = cfg.carried_arm().expect("it carries an arm");
    assert_eq!(arm.tool_link, "tool0");
    assert_eq!(hand(&cfg).on.as_deref(), Some("tool"));
    let mut sim = simulation();
    // The arm is drawn with the robot.
    assert_eq!(sim.visuals().len(), sim.poses().len());
    assert!(sim.tool().is_some());
    // Its joints are measured, with the URDF's names.
    let joints = (0..STEPS_PER_SECOND)
        .find_map(|_| sim.step().and_then(|s| s.joints))
        .expect("joint states within a second");
    assert!(joints.name.iter().any(|n| n == "joint_1"), "{joints:?}");
    assert!(sim.link_place("tool").is_some() && sim.link_place("upper_arm").is_some());
    assert!(sim.link_place("nothing").is_none());
}

/// The tool moves as far as the robot drives.
#[test]
fn the_arm_moves_with_the_robot() {
    let mut sim = simulation();
    run_for(&mut sim, 1.0);
    let (from, tool) = (sim.truth().pose.position, tip(&sim));
    let ahead = Command::Velocity(Twist {
        linear: [0.5, 0.0, 0.0],
        ..Twist::default()
    });
    for _ in 0..2 * STEPS_PER_SECOND {
        sim.command(&ahead).unwrap();
        sim.step();
    }
    run_for(&mut sim, 1.0);
    let driven = distance(sim.truth().pose.position, from);
    let moved = distance(tip(&sim), tool);
    assert!(driven > 0.5, "it drove {driven} m");
    assert!(
        (moved - driven).abs() < 0.03,
        "drove {driven} m, the tool moved {moved} m"
    );
}

/// A line step moves the tool to a point in the world, and the robot stands
/// still meanwhile.
#[test]
fn a_line_moves_the_tool_while_the_robot_stands() {
    let (cfg, scene) = load();
    let mut run = Runner::new(&cfg, &scene).unwrap();
    for _ in 0..STEPS_PER_SECOND {
        run.step().unwrap();
    }
    let robot = run.sim.truth().pose.position;
    let from = tip(&run.sim);
    let goal = [from[0] + 0.15, from[1] + 0.05, from[2] + 0.05];
    run.goals = vec![Step::Line(Pose::at(goal))].into();
    let end = run.sim.time() + 15.0;
    while run.sim.time() < end && !run.done() {
        run.step().unwrap();
    }
    let state = run.brain.state();
    assert_eq!(state, State::Reached, "{:?}", run.brain.reason());
    let off = distance(tip(&run.sim), goal);
    assert!(off < 0.02, "the tool stopped {off} m from the goal");
    let moved = distance(run.sim.truth().pose.position, robot);
    assert!(moved < 0.02, "the robot moved {moved} m");
}

/// A camera on the tool goes where the tool goes, and looks from there.
#[test]
fn a_camera_on_the_tool_moves_with_it() {
    let (cfg, scene) = load();
    let camera = hand(&cfg);
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    run_for(&mut sim, 0.5);
    // Where the floor that it sees is: around the middle of its view.
    let middle = |sim: &Simulation| {
        let points = sim.look(&camera).points;
        assert!(!points.is_empty(), "it sees the floor");
        let n = points.len() as f64;
        let sum = |k: usize| points.iter().map(|p| f64::from(p[k])).sum::<f64>() / n;
        [sum(0), sum(1), 0.0]
    };
    let (seen, tool) = (middle(&sim), tip(&sim));
    // The first joint turns the arm about its upright axis.
    let turn = Command::Trajectory(JointTrajectory {
        joint_names: vec!["joint_1".into()],
        points: vec![JointTrajectoryPoint {
            positions: vec![0.6],
            time_from_start: Time::from_secs(1.0),
            ..Default::default()
        }],
        ..Default::default()
    });
    sim.command(&turn).unwrap();
    run_for(&mut sim, 2.0);
    let (now_seen, now_tool) = (middle(&sim), tip(&sim));
    let went = [0, 1].map(|k| now_tool[k] - tool[k]);
    let looked = [0, 1].map(|k| now_seen[k] - seen[k]);
    assert!(went[0].hypot(went[1]) > 0.1, "the tool moved by {went:?}");
    let apart = (went[0] - looked[0]).hypot(went[1] - looked[1]);
    assert!(
        apart < 0.06,
        "the tool moved by {went:?}, the view by {looked:?}"
    );
    // And the 3D view puts it on the tool.
    let (at, _) = sim.link_place("tool").unwrap();
    let at = at.map(f64::from);
    assert!(distance(at, now_tool) < 1e-3, "{at:?} {now_tool:?}");
}

/// A sensor on a link that the arm does not have is an error that names it.
#[test]
fn a_sensor_on_a_missing_link_is_an_error() {
    let (mut cfg, scene) = load();
    let RobotKind::Mobile(m) = &mut cfg.kind else {
        panic!("a wheeled robot");
    };
    for c in m.cameras.iter_mut().filter(|c| c.on.is_some()) {
        c.on = Some("wrist_9".into());
    }
    let error = match Simulation::new(&cfg, &scene) {
        Ok(_) => panic!("it took a link that is not there"),
        Err(e) => format!("{e:#}"),
    };
    assert!(error.contains("wrist_9"), "{error}");
    // It lists the links there are.
    assert!(error.contains("wrist_1"), "{error}");
}

/// With its arm at home, the robot stands firm and level.
#[test]
fn the_robot_does_not_tip_over_with_its_arm() {
    let mut sim = simulation();
    let tool = tip(&sim);
    run_for(&mut sim, 2.0);
    let [x, y, _, _] = sim.truth().pose.orientation;
    // How much its z axis points up.
    let up = 1.0 - 2.0 * (x * x + y * y);
    assert!(up > 0.995, "it leans: {up}");
    let [_, _, z] = sim.truth().pose.position;
    assert!(z.abs() < 0.02, "its base is {z} m above the floor");
    let sagged = distance(tip(&sim), tool);
    assert!(sagged < 0.02, "the tool sagged {sagged} m");
}
