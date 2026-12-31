//! Robots that carry an arm: the arm rides along when the robot drives,
//! reaches for points in the world while the robot stands still, and carries
//! a camera that moves with it.

use robo_brain::State;
use robo_msgs::{
    Camera, Command, HAND_POSE, HOME_POSE, JointTrajectory, JointTrajectoryPoint, Localization,
    Pose, RobotConfig, RobotKind, Step, Time, Touch, Twist, Words,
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
    let goal = [from[0] + 0.05, from[1] + 0.1, from[2] + 0.1];
    run.lead.goals = vec![Step::Line(Pose::at(goal))].into();
    let end = run.sim.time() + 15.0;
    while run.sim.time() < end && !run.done() {
        run.step().unwrap();
    }
    let state = run.lead.brain.state();
    assert_eq!(state, State::Reached, "{:?}", run.lead.brain.reason());
    let off = distance(tip(&run.sim), goal);
    assert!(off < 0.02, "the tool stopped {off} m from the goal");
    let moved = distance(run.sim.truth().pose.position, robot);
    assert!(moved < 0.02, "the robot moved {moved} m");
}

/// A walking robot as big as a Go2 that carries the same arm on its back.
fn dog_with_arm() -> RobotConfig {
    let text = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.31, 0.4]\nmass = 15.0\n\
                max_speed = 1.5\nmax_accel = 1.0\nmax_turn = 1.5\n\
                [type.legged.lidar]\nposition = [0.2, 0.0, 0.3]\nrays = 360\n\
                min_range = 0.1\nrange = 12.0\n";
    let mut dog = RobotConfig::parse(text).unwrap();
    let (cfg, _) = load();
    let mut arm = cfg.carried_arm().expect("an arm").clone();
    arm.mount = [0.15, 0.0, 0.4];
    let RobotKind::Legged(legged) = &mut dog.kind else {
        panic!("a walking robot");
    };
    legged.arm = Some(arm);
    dog
}

/// Steps until the steps are all done, for at most `seconds`.
fn finish(run: &mut Runner, seconds: f64) {
    let end = run.sim.time() + seconds;
    while run.sim.time() < end && !(run.lead.goals.is_empty() && run.done()) {
        run.step().unwrap();
    }
}

/// While a walking robot sits, its body and the arm on it are lower, and a
/// line step still brings the tool to the point in the world.
#[test]
fn a_sitting_robot_reaches_with_its_arm() {
    let (_, scene) = load();
    let mut cfg = dog_with_arm();
    // So that only the arm's aim counts, not where the robot thinks it is.
    cfg.navigation.localization = Localization::Perfect;
    let mut run = Runner::new(&cfg, &scene).unwrap();
    for _ in 0..STEPS_PER_SECOND {
        run.step().unwrap();
    }
    let standing = tip(&run.sim);
    run.lead.goals = vec![Step::Sit].into();
    finish(&mut run, 10.0);
    // Let the body settle.
    for _ in 0..STEPS_PER_SECOND / 2 {
        run.step().unwrap();
    }
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    assert!(run.sim.sitting());
    let from = tip(&run.sim);
    let sank = standing[2] - from[2];
    assert!(sank > 0.1, "the arm went down only {sank} m");
    let goal = [from[0] + 0.05, from[1] + 0.1, from[2] + 0.1];
    run.lead.goals = vec![Step::Line(Pose::at(goal))].into();
    finish(&mut run, 15.0);
    let state = run.lead.brain.state();
    assert_eq!(state, State::Reached, "{:?}", run.lead.brain.reason());
    let off = distance(tip(&run.sim), goal);
    assert!(off < 0.02, "the tool stopped {off} m from the goal");
    // It did not stand up for it.
    assert!(run.sim.sitting());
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

/// The carried arm's joints now, once the runner has measured them.
fn arm_joints(run: &mut Runner) -> Vec<f64> {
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

/// Joint angles set by hand, as with the sliders, go joint by joint as a
/// pose with a name does: also leaning back over the walking robot, where
/// no straight line of the tool leads. Home brings the arm back.
#[test]
fn a_carried_arm_leans_back_and_comes_home() {
    let (_, scene) = load();
    let mut cfg = dog_with_arm();
    cfg.navigation.localization = Localization::Perfect;
    let home = cfg.carried_arm().expect("an arm").home.clone();
    let mut run = Runner::new(&cfg, &scene).unwrap();
    for _ in 0..STEPS_PER_SECOND {
        run.step().unwrap();
    }
    let mut back = home.clone();
    back[1] = -0.8;
    assert_eq!(run.add_pose(HAND_POSE, &back), Ok(()));
    let words = |name: &str| Words::new(name).unwrap();
    run.lead.goals = vec![Step::Pose(words(HAND_POSE))].into();
    finish(&mut run, 20.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let state = run.lead.brain.state();
    assert_eq!(state, State::Reached, "{:?}", run.lead.brain.reason());
    let q = arm_joints(&mut run);
    let off = (q[1] - back[1]).abs();
    assert!(off < 0.03, "joint_2 is at {}, not {}", q[1], back[1]);
    run.lead.goals = vec![Step::Pose(words(HOME_POSE))].into();
    finish(&mut run, 20.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let q = arm_joints(&mut run);
    for (a, b) in q.iter().zip(&home) {
        assert!((a - b).abs() < 0.03, "the joints are {q:?}, not {home:?}");
    }
}

/// The angle of `name` of the robot's 3D model now.
fn model_joint(run: &Runner, name: &str) -> f64 {
    let joints = run.sim.body_joints_of(0);
    let found = joints.iter().find(|j| j.name == name);
    found.expect("a joint of the model").angle
}

/// A walking robot with a 3D model and an arm on its back, as a Go2 with an
/// arm mounted on it, takes the arm's saved poses by name: as a step for the
/// arm, and as a body pose. One name that the model and the arm both have
/// moves both; one that only the arm has moves the arm, and the model keeps
/// its pose.
#[test]
fn a_walking_robot_with_a_model_takes_its_arms_poses() {
    let (_, scene) = load();
    let mut cfg = dog_with_arm();
    cfg.navigation.localization = Localization::Perfect;
    let home = cfg.carried_arm().expect("an arm").home.clone();
    let (mut up, mut wave) = (home.clone(), home.clone());
    (up[0], wave[0]) = (0.3, -0.3);
    let arm = cfg.arm_mut().expect("an arm");
    arm.poses.insert("up".into(), up.clone());
    arm.poses.insert("wave".into(), wave.clone());
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let skin = cfg.skin_mut().expect("a model");
    skin.model = Some(format!("{root}/robots/arm6.urdf").into());
    let bend = [("joint_4".to_owned(), 0.6)].into_iter().collect();
    skin.poses.insert("wave".into(), bend);
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let words = |name: &str| Words::new(name).unwrap();
    let at = |q: &[f64], pose: &[f64]| q.iter().zip(pose).all(|(a, b)| (a - b).abs() < 0.03);

    run.lead.goals = vec![Step::Pose(words("up"))].into();
    finish(&mut run, 20.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let state = run.lead.brain.state();
    assert_eq!(state, State::Reached, "{:?}", run.lead.brain.reason());
    let q = arm_joints(&mut run);
    assert!(at(&q, &up), "the joints are {q:?}, not {up:?}");

    run.lead.goals = vec![Step::Body(words("wave"))].into();
    finish(&mut run, 20.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let state = run.lead.brain.state();
    assert_eq!(state, State::Reached, "{:?}", run.lead.brain.reason());
    let bent = model_joint(&run, "joint_4");
    assert!(
        (bent - 0.6).abs() < 1e-9,
        "the model's joint_4 is at {bent}"
    );
    let q = arm_joints(&mut run);
    assert!(at(&q, &wave), "the joints are {q:?}, not {wave:?}");

    // Only the arm has "home".
    run.lead.goals = vec![Step::Body(words(HOME_POSE))].into();
    finish(&mut run, 20.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let bent = model_joint(&run, "joint_4");
    assert!(
        (bent - 0.6).abs() < 1e-9,
        "the model's joint_4 is at {bent}"
    );
    let q = arm_joints(&mut run);
    assert!(at(&q, &home), "the joints are {q:?}, not {home:?}");
}

/// A depth camera can sit on a link of the arm that a walking robot
/// carries, as an Orbbec Gemini at the wrist of a D1 on a Go2.
#[test]
fn a_walking_robot_carries_a_camera_on_its_arm() {
    let (_, scene) = load();
    let mut cfg = dog_with_arm();
    let sim = Simulation::new(&cfg, &scene).unwrap();
    let mounts = sim.mounts_of(0);
    let has = |link: &str| mounts.contains(&link);
    assert!(has("tool") && has("flange"), "{mounts:?}");
    // Beside the flange, looking along the tool, down to the floor.
    let mut wrist = Camera::at([0.05, 0.0, 0.03], -90.0);
    wrist.name = "gemini".into();
    wrist.on = Some("flange".into());
    let RobotKind::Legged(legged) = &mut cfg.kind else {
        panic!("a walking robot");
    };
    legged.cameras.push(wrist);
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    run_for(&mut sim, 0.5);
    let camera = cfg.cameras().last().expect("the camera").clone();
    let look = sim.look(&camera);
    assert!(look.depth.iter().any(|d| *d > 0.0), "it sees nothing");
}

/// The walking robot with two arms side by side: its first arm on its
/// right, and the one called "left" on its left.
fn dog_with_two_arms() -> RobotConfig {
    let mut dog = dog_with_arm();
    let RobotKind::Legged(legged) = &mut dog.kind else {
        panic!("a walking robot");
    };
    let first = legged.arm.as_mut().expect("an arm");
    first.mount = [0.15, -0.15, 0.4];
    let mut left = first.clone();
    left.name = "left".into();
    left.mount = [0.15, 0.15, 0.4];
    legged.more_arms.push(left);
    dog
}

/// The angle of `joint` of the robot's arm number `arm` now.
fn joint(sim: &Simulation, arm: usize, joint: &str) -> f64 {
    let state = sim.arm_joints_of(0, arm).expect("the arm");
    state.positions_of([joint]).expect("the joint")[0]
}

/// Each arm of a robot with two is simulated: its links go by its name, its
/// joints are measured with its name in front, and it moves on its own.
#[test]
fn a_walking_robot_moves_two_arms_on_their_own() {
    let (_, scene) = load();
    let cfg = dog_with_two_arms();
    let home = cfg.carried_arm().expect("an arm").home.clone();
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    assert_eq!(sim.arms_of(0), 2);
    // Both arms are drawn with the robot.
    assert_eq!(sim.visuals().len(), sim.poses().len());
    let mounts = sim.mounts_of(0);
    let has = |link: &str| mounts.contains(&link);
    assert!(
        has("tool") && has("left/tool") && has("left/flange"),
        "{mounts:?}"
    );
    let (right, left) = (sim.link_place("tool"), sim.link_place("left/tool"));
    let ([_, right_y, _], [_, left_y, _]) = (right.unwrap().0, left.unwrap().0);
    assert!(left_y > right_y + 0.2, "y {right_y} and {left_y}");
    let joints = (0..STEPS_PER_SECOND)
        .find_map(|_| sim.step().and_then(|s| s.joints))
        .expect("joint states within a second");
    let named = |n: &str| joints.name.iter().any(|j| j == n);
    assert!(named("joint_1") && named("left/joint_1"), "{joints:?}");
    // The left arm turns, the first one does not.
    let mut turned = home.clone();
    turned[0] = 0.5;
    sim.move_arm_of(0, 1, &turned, 1.0).unwrap();
    run_for(&mut sim, 2.0);
    let (first, left) = (joint(&sim, 0, "joint_1"), joint(&sim, 1, "joint_1"));
    assert!((left - 0.5).abs() < 0.03, "left joint_1: {left}");
    assert!((first - home[0]).abs() < 0.03, "first joint_1: {first}");
    // And the first one turns, while the left one stays.
    turned[0] = -0.5;
    sim.move_arm_of(0, 0, &turned, 1.0).unwrap();
    run_for(&mut sim, 2.0);
    let (first, left) = (joint(&sim, 0, "joint_1"), joint(&sim, 1, "joint_1"));
    assert!((first + 0.5).abs() < 0.03, "first joint_1: {first}");
    assert!((left - 0.5).abs() < 0.03, "left joint_1: {left}");
    // Home brings each back.
    sim.arm_home_of(0, 0, 1.0).unwrap();
    sim.arm_home_of(0, 1, 1.0).unwrap();
    run_for(&mut sim, 2.0);
    for arm in 0..2 {
        let at = joint(&sim, arm, "joint_1");
        assert!((at - home[0]).abs() < 0.03, "arm {arm}: {at}");
    }
    // There is no third arm.
    assert!(sim.move_arm_of(0, 2, &home, 1.0).is_err());
}

/// The brain moves each arm to its poses by name, "left/..." for the one
/// called "left", joint by joint, and brings both home.
#[test]
fn both_arms_go_to_their_poses_and_home() {
    let (_, scene) = load();
    let mut cfg = dog_with_two_arms();
    cfg.navigation.localization = Localization::Perfect;
    let home = cfg.carried_arm().expect("an arm").home.clone();
    let mut run = Runner::new(&cfg, &scene).unwrap();
    for _ in 0..STEPS_PER_SECOND {
        run.step().unwrap();
    }
    // Each turns away from the other.
    let (mut right, mut left) = (home.clone(), home.clone());
    (right[0], left[0]) = (-0.3, 0.3);
    assert_eq!(run.add_pose("out", &right), Ok(()));
    assert_eq!(run.add_pose("left/out", &left), Ok(()));
    let words = |name: &str| Words::new(name).unwrap();
    let steps = vec![Step::Pose(words("out")), Step::Pose(words("left/out"))];
    run.lead.goals = steps.into();
    finish(&mut run, 30.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let state = run.lead.brain.state();
    assert_eq!(state, State::Reached, "{:?}", run.lead.brain.reason());
    let first = joint(&run.sim, 0, "joint_1");
    let second = joint(&run.sim, 1, "joint_1");
    assert!((first + 0.3).abs() < 0.03, "first joint_1: {first}");
    assert!((second - 0.3).abs() < 0.03, "left joint_1: {second}");
    let steps = vec![Step::Pose(words("left/home")), Step::Pose(words(HOME_POSE))];
    run.lead.goals = steps.into();
    finish(&mut run, 30.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let names: Vec<String> = (1..=6).map(|i| format!("joint_{i}")).collect();
    for arm in 0..2 {
        let state = run.sim.arm_joints_of(0, arm).expect("the arm");
        let q = state.positions_of(names.iter().map(String::as_str));
        let q = q.expect("its joints");
        for (a, b) in q.iter().zip(&home) {
            assert!((a - b).abs() < 0.03, "arm {arm}: {q:?}, not {home:?}");
        }
    }
}

/// The tool of the arm called "left" goes along a straight line to a point
/// in the world, as the first arm's does, while the first arm and the robot
/// stay where they are.
#[test]
fn the_other_arms_tool_moves_along_a_line() {
    let (_, scene) = load();
    let mut cfg = dog_with_two_arms();
    cfg.navigation.localization = Localization::Perfect;
    let mut run = Runner::new(&cfg, &scene).unwrap();
    for _ in 0..STEPS_PER_SECOND {
        run.step().unwrap();
    }
    let robot = run.sim.truth().pose.position;
    let first = tip(&run.sim);
    let from = run.sim.arm_tool_point_of(0, 1).expect("the left arm");
    let goal = [from[0] + 0.05, from[1] + 0.05, from[2] + 0.1];
    run.lead.brain.set_line_of(1, Pose::at(goal));
    let end = run.sim.time() + 15.0;
    while run.sim.time() < end && run.lead.brain.state() != State::Reached {
        run.step().unwrap();
    }
    let state = run.lead.brain.state();
    assert_eq!(state, State::Reached, "{:?}", run.lead.brain.reason());
    let left = run.sim.arm_tool_point_of(0, 1).expect("the left arm");
    let off = distance(left, goal);
    assert!(off < 0.02, "the left tool stopped {off} m from the goal");
    let still = distance(tip(&run.sim), first);
    assert!(still < 0.02, "the first tool moved {still} m");
    let moved = distance(run.sim.truth().pose.position, robot);
    assert!(moved < 0.02, "the robot moved {moved} m");
}

/// A line step that names the arm "left" moves that arm's tool, as a step
/// of the robot's steps; a name that no arm has fails the steps.
#[test]
fn a_line_step_moves_the_named_arms_tool() {
    let (_, scene) = load();
    let mut cfg = dog_with_two_arms();
    cfg.navigation.localization = Localization::Perfect;
    let mut run = Runner::new(&cfg, &scene).unwrap();
    for _ in 0..STEPS_PER_SECOND {
        run.step().unwrap();
    }
    let first = tip(&run.sim);
    let from = run.sim.arm_tool_point_of(0, 1).expect("the left arm");
    let goal = [from[0] + 0.05, from[1] + 0.05, from[2] + 0.1];
    let left = Words::new("left").unwrap();
    run.lead.goals = vec![Step::LineOf(left, Pose::at(goal))].into();
    finish(&mut run, 15.0);
    assert_eq!(run.lead.failed, None);
    let state = run.lead.brain.state();
    assert_eq!(state, State::Reached, "{:?}", run.lead.brain.reason());
    let reached = run.sim.arm_tool_point_of(0, 1).expect("the left arm");
    let off = distance(reached, goal);
    assert!(off < 0.02, "the left tool stopped {off} m from the goal");
    let still = distance(tip(&run.sim), first);
    assert!(still < 0.02, "the first tool moved {still} m");
    let right = Words::new("right").unwrap();
    run.lead.goals = vec![Step::LineOf(right, Pose::at(goal))].into();
    finish(&mut run, 1.0);
    let failed = run.lead.failed.take().unwrap_or_default();
    assert!(failed.contains("no arm called 'right'"), "{failed}");
}

/// A touch sensor in the table of the arm called "left" sits on that arm's
/// tool, and feels what is around it there.
#[test]
fn a_touch_sensor_on_the_other_arm_feels() {
    let (_, scene) = load();
    let mut cfg = dog_with_two_arms();
    let touch = |name: &str, radius: f64| Touch {
        name: name.into(),
        position: [0.0; 3],
        radius,
        on: None,
    };
    let RobotKind::Legged(legged) = &mut cfg.kind else {
        panic!("a walking robot");
    };
    let left = &mut legged.more_arms[0];
    // One that reaches down to the floor, and one that feels only the air.
    left.touches = vec![touch("left_far", 1.0), touch("left_tip", 0.01)];
    let all = cfg.all_touches();
    let on: Vec<Option<&str>> = all.iter().map(|t| t.on.as_deref()).collect();
    assert_eq!(on, [Some("left/tool"), Some("left/tool")]);
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    run_for(&mut sim, 1.0);
    assert_eq!(sim.touching_of(0, "left_far"), Some(true));
    assert_eq!(sim.touching_of(0, "left_tip"), Some(false));
}
