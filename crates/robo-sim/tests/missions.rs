//! Whole missions: real physics, real sensors, and the brain that also runs on
//! the robot.

use robo_brain::{State, kinematics::Chain};
use robo_msgs::{Command, Pose, RobotConfig, RobotKind, Twist};
use robo_sim::{Runner, STEPS_PER_SECOND, Scene, Simulation};

fn load(robot: &str, scene: &str) -> (RobotConfig, Scene) {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    (
        RobotConfig::load(format!("{root}/robots/{robot}.toml")).unwrap(),
        Scene::load(format!("{root}/scenes/{scene}.toml")).unwrap(),
    )
}

fn position(sim: &Simulation) -> [f64; 3] {
    sim.truth().pose.position
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(a, b)| (a - b).powi(2))
        .sum::<f64>()
        .sqrt()
}

/// Tells the robot a constant velocity for some seconds.
fn drive(sim: &mut Simulation, linear: [f64; 3], turn: f64, seconds: f64) {
    for _ in 0..(seconds * STEPS_PER_SECOND as f64) as u32 {
        sim.command(&Command::Velocity(Twist {
            linear,
            angular: [0.0, 0.0, turn],
        }))
        .unwrap();
        sim.step();
    }
}

fn mission(robot: &str, goal: [f64; 3], tolerance: f64) {
    let (cfg, scene) = load(robot, "warehouse");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let (state, hit) = run.run_to(Pose::at(goal), 120.0).unwrap();
    let at = position(&run.sim);
    println!("{robot}: {state:?} at {at:?} after {:.1} s", run.sim.time());
    assert_eq!(state, State::Reached, "ended at {at:?}");
    assert!(distance(at, goal) < tolerance, "ended at {at:?}");
    assert!(!hit, "touched an obstacle");
}

#[test]
fn amr_crosses_the_warehouse() {
    mission("amr", [10.0, 6.0, 0.0], 0.2);
}

#[test]
fn omni_agv_crosses_the_warehouse() {
    mission("agv_omni", [10.0, 6.0, 0.0], 0.2);
}

#[test]
fn drone_crosses_the_warehouse() {
    mission("quadcopter", [10.0, 6.0, 1.5], 0.35);
}

#[test]
fn wheels_do_what_they_are_told() {
    for robot in ["amr", "agv_omni"] {
        let (cfg, scene) = load(robot, "empty");
        let mut sim = Simulation::new(&cfg, &scene).unwrap();
        drive(&mut sim, [0.5, 0.0, 0.0], 0.0, 4.0);
        let [x, y, z] = position(&sim);
        assert!(
            (x - 2.0).abs() < 0.1 && y.abs() < 0.03 && z.abs() < 0.02,
            "{robot}: {x} {y} {z}"
        );
        drive(&mut sim, [0.0; 3], 0.5, 2.0);
        let yaw = sim.truth().pose.yaw();
        println!("{robot}: {x:.3} m, {yaw:.3} rad");
        assert!((yaw - 1.0).abs() < 0.1, "{robot}: turned {yaw}");
    }
}

#[test]
fn robots_stop_when_the_brain_dies() {
    for robot in ["amr", "agv_omni", "quadcopter"] {
        let (cfg, scene) = load(robot, "empty");
        let mut sim = Simulation::new(&cfg, &scene).unwrap();
        drive(&mut sim, [0.8, 0.0, 0.5], 0.0, 2.0);
        for _ in 0..3 * STEPS_PER_SECOND {
            sim.step();
        }
        let v = sim.truth().twist.linear;
        assert!(distance(v, [0.0; 3]) < 0.05, "{robot} still moves at {v:?}");
    }
}

#[test]
fn arm_reaches_poses_with_its_real_joints() {
    let (cfg, scene) = load("arm6", "workcell");
    let RobotKind::Arm(arm) = &cfg.kind else {
        panic!()
    };
    let chain = Chain::of(arm).unwrap();
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let down = [0.0, 1.0, 0.0, 0.0];
    for goal in [[0.55, 0.2, 0.25], [0.45, -0.3, 0.4], [-0.4, 0.4, 0.3]] {
        let (state, _) = run
            .run_to(
                Pose {
                    position: goal,
                    orientation: down,
                },
                20.0,
            )
            .unwrap();
        assert_eq!(state, State::Reached);
        // Let it settle.
        for _ in 0..STEPS_PER_SECOND / 2 {
            run.step().unwrap();
        }
        let joints = loop {
            if let Some(s) = run.step().unwrap() {
                break s.joints.unwrap();
            }
        };
        let tool = chain.tool(&joints.position);
        let error = distance(tool.translation.vector.into(), goal);
        println!("arm: {:.2} mm off", error * 1000.0);
        assert!(error < 0.003, "{error}");
        let points_down = tool.rotation * nalgebra::Vector3::z();
        assert!(points_down.z < -0.999);
    }
}

#[test]
fn brain_and_physics_agree_about_the_arm() {
    let (cfg, scene) = load("arm6", "empty");
    let RobotKind::Arm(arm) = &cfg.kind else {
        panic!()
    };
    let chain = Chain::load(&arm.urdf, "flange").unwrap();
    let sim = Simulation::new(&cfg, &scene).unwrap();
    let want = chain.tool(&arm.home) * nalgebra::Point3::new(0.0, 0.0, 0.0475);
    let got = sim.poses().last().unwrap().0.map(f64::from);
    assert!(distance(got, want.into()) < 1e-3, "{got:?} {want:?}");
}

#[test]
fn impossible_goals_are_reported() {
    let (cfg, scene) = load("arm6", "empty");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    assert_eq!(
        run.run_to(Pose::at([3.0, 0.0, 0.3]), 2.0).unwrap().0,
        State::Blocked
    );
    let (cfg, scene) = load("amr", "warehouse");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    // Outside the hall.
    assert_eq!(
        run.run_to(Pose::at([0.0, 11.0, 0.0]), 90.0).unwrap().0,
        State::Blocked
    );
}

#[test]
fn runs_are_repeatable() {
    let end = || {
        let (cfg, scene) = load("amr", "warehouse");
        let mut run = Runner::new(&cfg, &scene).unwrap();
        run.run_to(Pose::at([0.0, -6.0, 0.0]), 8.0).unwrap();
        position(&run.sim)
    };
    assert_eq!(end(), end());
}

#[test]
fn a_digital_twin_shows_the_arm_as_measured() {
    let (cfg, scene) = load("arm6", "empty");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let mut twin = Simulation::new(&cfg, &scene).unwrap();
    run.run_to(Pose::at([0.3, 0.4, 0.4]), 20.0).unwrap();
    while run.step().unwrap().map(|s| twin.mirror(&s)).is_none() {}
    for ((a, _), (b, _)) in twin.poses().into_iter().zip(run.sim.poses()) {
        assert!(
            distance(a.map(f64::from), b.map(f64::from)) < 1e-3,
            "{a:?} {b:?}"
        );
    }
}

#[test]
fn arm_reaches_around_an_obstacle() {
    let (cfg, _) = load("arm6", "empty");
    let wall = "name = \"Wall\"\nfloor = [6.0, 6.0]\n\
                [[box]]\npos = [0.5, 0.3, 0.2]\nsize = [0.3, 0.04, 0.4]\n";
    let goal = |y| Pose {
        position: [0.45, y, 0.25],
        orientation: [0.0, 1.0, 0.0, 0.0],
    };
    let mut run = Runner::new(&cfg, &Scene::parse(wall).unwrap()).unwrap();
    for y in [0.1, 0.5, 0.1] {
        let (state, hit) = run.run_to(goal(y), 40.0).unwrap();
        assert_eq!(state, State::Reached, "{:?}", run.brain.reason());
        assert!(!hit, "touched the wall");
    }
    // Inside the wall.
    assert_eq!(run.run_to(goal(0.3), 2.0).unwrap().0, State::Blocked);
    assert!(run.brain.reason().unwrap().contains("obstacle"));
}

#[test]
fn walking_robots_and_blind_robots_cross_the_warehouse() {
    let (_, scene) = load("amr", "warehouse");
    let dog = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.3, 0.4]\nmass = 15.0\n\
               max_speed = 1.5\nmax_accel = 1.0\nmax_turn = 1.5\n";
    let laser = "[type.legged.lidar]\nposition = [0.2, 0.0, 0.3]\nrays = 360\n\
                 min_range = 0.1\nrange = 12.0\n";
    // Without a laser scanner it cannot see the person in the aisle, so it
    // goes where nobody walks.
    for (text, goal) in [
        (format!("{dog}{laser}"), [10.0, 6.0]),
        (dog.into(), [9.0, -6.5]),
    ] {
        let cfg = RobotConfig::parse(&text).unwrap();
        let mut run = Runner::new(&cfg, &scene).unwrap();
        let (state, hit) = run
            .run_to(Pose::at([goal[0], goal[1], 0.0]), 120.0)
            .unwrap();
        assert_eq!(state, State::Reached);
        assert!(!hit, "touched an obstacle");
    }
}

/// The physics leaves out links without shapes and mass.
#[test]
fn empty_links_do_not_shift_the_3d_model() {
    let (mut cfg, scene) = load("arm6", "empty");
    let shown = |cfg: &RobotConfig| Simulation::new(cfg, &scene).unwrap().poses();
    let want = shown(&cfg);
    let RobotKind::Arm(arm) = &mut cfg.kind else {
        panic!("not an arm")
    };
    let text = std::fs::read_to_string(&arm.urdf).unwrap();
    let start = text.find("<link").unwrap();
    let root = text[start..].split('"').nth(1).unwrap().to_owned();
    let (head, tail) = text.split_at(start);
    let text = format!(
        "{head}<link name=\"empty\"/><joint name=\"empty_joint\" type=\"fixed\">\
         <parent link=\"empty\"/><child link=\"{root}\"/></joint>{tail}"
    );
    let file = std::env::temp_dir().join(format!("robo-sim-empty-{}.urdf", std::process::id()));
    std::fs::write(&file, text).unwrap();
    arm.urdf = file.clone();
    let got = shown(&cfg);
    std::fs::remove_file(file).unwrap();
    assert_eq!(got.len(), want.len());
    for ((a, _), (b, _)) in got.iter().zip(&want) {
        assert!(
            a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-4),
            "{a:?} is not {b:?}"
        );
    }
}
