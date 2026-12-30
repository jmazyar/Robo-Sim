//! Whole missions: real physics, real sensors, and the brain that also runs on
//! the robot.

use robo_brain::{State, kinematics::Chain};
use robo_msgs::{Command, Inertial, Motors, Pose, RobotConfig, RobotKind, Step, Twist};
use robo_sim::scene::{BoxItem, CylinderItem, Surface, Zone};
use robo_sim::suite::{Expect, Goal, Pass, Suite, Vary};
use robo_sim::{Faults, Runner, STEPS_PER_SECOND, Scene, Simulation};
use std::path::PathBuf;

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

/// A turning laser scanner measures its rays one after the other, and its
/// scans say when, as real drivers do.
#[test]
fn laser_scanners_turn() {
    let (cfg, scene) = load("amr", "warehouse");
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    let scan = (0..STEPS_PER_SECOND)
        .find_map(|_| sim.step().and_then(|s| s.scan))
        .expect("a scan within a second");
    assert!(scan.time_increment > 0.0);
    let took = f64::from(scan.time_increment) * scan.ranges.len() as f64;
    assert!((took - f64::from(scan.scan_time)).abs() < 1e-3);
    assert!(
        scan.header.stamp.secs() < sim.time(),
        "stamped when it began"
    );
}

/// The robot plans its way around a zone to keep out of, and a suite checks
/// where it went.
#[test]
fn robots_keep_out_of_zones() {
    let (cfg, mut scene) = load("amr", "empty");
    scene.start = [-3.0, 0.0, 0.0];
    scene.zones = vec![
        Zone {
            name: "Middle".into(),
            at: [0.0, 0.0],
            size: [1.0, 3.0],
            keep_out: true,
        },
        Zone {
            name: "Dock".into(),
            at: [3.0, 0.0],
            size: [1.0, 1.0],
            keep_out: false,
        },
    ];
    let expect = |thing: &str, ends_in: Option<&str>, never_in: Option<&str>| Expect {
        thing: thing.into(),
        ends_in: ends_in.map(Into::into),
        never_in: never_in.map(Into::into),
        state: None,
    };
    let suite = Suite {
        name: "Keep out".into(),
        robot: PathBuf::new(),
        scene: PathBuf::new(),
        runs: 1,
        goals: vec![Goal::At([3.0, 0.0, 0.0])],
        vary: Vary::default(),
        faults: Faults::default(),
        pass: Pass::default(),
        expect: vec![
            expect("robot", Some("dock"), None),
            expect("robot", None, Some("Middle")),
        ],
        others: Vec::new(),
    };
    let out = suite.run(&cfg, &scene, 1).unwrap();
    assert!(out.success, "{:?}", out.problem);
    // Without keeping out, it drives straight through.
    scene.zones[0].keep_out = false;
    let out = suite.run(&cfg, &scene, 1).unwrap();
    assert_eq!(out.problem.as_deref(), Some("the robot went into Middle"));
    // A thing that is not there is an error.
    let wrong = Suite {
        expect: vec![expect("unicorn", Some("Dock"), None)],
        ..suite
    };
    assert!(wrong.run(&cfg, &scene, 1).is_err());
}

/// A fixed box, as the scene editor makes it.
fn plain_box(pos: [f32; 3], size: [f32; 3]) -> BoxItem {
    BoxItem {
        pos,
        size,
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
    }
}

/// The empty scene with these things in it, and the AMR at its centre.
fn amr_with(boxes: Vec<BoxItem>) -> Simulation {
    let (cfg, mut scene) = load("amr", "empty");
    scene.start = [0.0, 0.0, 0.0];
    scene.boxes.extend(boxes);
    Simulation::new(&cfg, &scene).unwrap()
}

/// How far the laser scanner sees straight ahead, in its second scan.
fn ahead(sim: &mut Simulation) -> f32 {
    let scan = (0..2 * STEPS_PER_SECOND)
        .filter_map(|_| sim.step().and_then(|s| s.scan))
        .nth(1)
        .expect("two scans");
    scan.ranges[scan.ranges.len() / 2]
}

/// Lasers see through glass, and get nothing back from dark, shiny things.
#[test]
fn lasers_see_through_glass_and_not_dark_things() {
    for surface in Surface::ALL {
        let wall = BoxItem {
            surface,
            ..plain_box([2.0, 0.0, 0.5], [0.2, 2.0, 1.0])
        };
        let seen = ahead(&mut amr_with(vec![wall]));
        match surface {
            Surface::Plain => assert!((seen - 1.9).abs() < 0.1, "saw {seen} m"),
            _ => assert!(seen.is_infinite() || seen > 2.5, "{surface:?} saw {seen}"),
        }
    }
}

/// The robot drives up a ramp and over a sill, as the scene editor makes
/// them.
///
/// Not yet: the castors are fixed to the body, so where a ramp begins they hold
/// the driven wheels off the floor, and the wheels are too weak for the sill.
/// It needs castors on springs, tuned so that a parked robot still rests.
#[test]
#[ignore = "castors without springs stall at ramps and sills"]
fn robots_drive_up_ramps_and_over_sills() {
    // High at x = 3, and its top 1 cm below the floor at x = 1, as the edge of
    // a real ramp is thin: castors meet its slope and not its edge.
    let tilt: f32 = 0.12;
    let middle = tilt.sin() - 0.03 * tilt.cos() - 0.01;
    let ramp = BoxItem {
        pitch: -tilt.to_degrees(),
        ..plain_box([2.0, 0.0, middle], [2.0, 1.2, 0.06])
    };
    let mut sim = amr_with(vec![ramp]);
    let start = position(&sim);
    drive(&mut sim, [0.5, 0.0, 0.0], 0.0, 5.0);
    let at = position(&sim);
    assert!(at[0] > 1.8, "stopped at {at:?}");
    assert!(at[2] - start[2] > 0.08, "did not climb: {at:?}");

    let mut sim = amr_with(vec![plain_box([1.0, 0.0, 0.015], [0.1, 1.0, 0.03])]);
    drive(&mut sim, [0.5, 0.0, 0.0], 0.0, 5.0);
    let at = position(&sim);
    assert!(at[0] > 1.8, "stopped at the sill: {at:?}");
}

/// Motors that react late, that do not manage slow speeds, and wheels that
/// slip on a smooth floor.
#[test]
fn sloppy_motors_and_a_smooth_floor() {
    let moved = |faults: Faults, speed: f64, seconds: f64| {
        let mut sim = amr_with(Vec::new());
        sim.set_faults(faults);
        drive(&mut sim, [speed, 0.0, 0.0], 0.0, seconds);
        position(&sim)[0]
    };
    let good = Faults::default();
    assert!(moved(good, 0.1, 2.0) > 0.1, "it should creep");
    let deadband = Faults {
        deadband: 0.2,
        ..good
    };
    let crept = moved(deadband, 0.1, 2.0);
    assert!(crept.abs() < 0.02, "crept {crept} m");

    let late = Faults {
        command_delay: 1.0,
        ..good
    };
    let early = moved(late, 0.5, 0.8);
    assert!(early.abs() < 0.02, "moved {early} m too early");
    assert!(moved(late, 0.5, 2.0) > 0.2, "the command never arrived");

    let normal = moved(good, 1.0, 1.0);
    let smooth = Faults {
        slip: 0.95,
        ..Faults::default()
    };
    let slipped = moved(smooth, 1.0, 1.0);
    assert!(slipped < 0.7 * normal, "{slipped} m, not {normal} m");
}

/// Motors that answer late, go less far than told, or speed up slowly, as
/// the robot file's `[motors]` say when it is matched to a real robot.
#[test]
fn motors_matched_to_a_real_robot() {
    let moved = |motors: Motors, seconds: f64| {
        let (mut cfg, mut scene) = load("amr", "empty");
        scene.start = [0.0, 0.0, 0.0];
        cfg.motors = motors;
        let mut sim = Simulation::new(&cfg, &scene).unwrap();
        drive(&mut sim, [0.5, 0.0, 0.0], 0.0, seconds);
        position(&sim)[0]
    };
    let usual = Motors::default();
    let normal = moved(usual, 3.0);
    let half = Motors {
        speed_scale: 0.5,
        ..usual
    };
    let less = moved(half, 3.0);
    assert!(
        (less - normal / 2.0).abs() < 0.1 * normal,
        "{less} m, not half of {normal} m"
    );
    let late = Motors {
        response_delay: 1.0,
        ..usual
    };
    let early = moved(late, 0.8);
    assert!(early.abs() < 0.02, "moved {early} m too early");
    assert!(moved(late, 2.0) > 0.2, "the command never arrived");
    let slowly = Motors {
        speed_up: 0.5,
        ..usual
    };
    let start = moved(slowly, 0.5);
    let quick = moved(usual, 0.5);
    assert!(start < 0.6 * quick, "{start} m, not less than {quick} m");
}

/// `speed_up` also slows the start of robots that drive on omni wheels, walk
/// or fly, and 0 leaves each as quick as it always was.
#[test]
fn every_robot_that_moves_speeds_up_as_its_motors_say() {
    let (_, mut scene) = load("amr", "empty");
    scene.start = [0.0, 0.0, 0.0];
    let dog = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.3, 0.4]\nmass = 15.0\n\
               max_speed = 1.5\nmax_accel = 1.0\nmax_turn = 1.5\n";
    // Ahead on the floor, and up in the air.
    let robots = [
        (load("agv_omni", "empty").0, [0.5, 0.0, 0.0], 0),
        (RobotConfig::parse(dog).unwrap(), [0.5, 0.0, 0.0], 0),
        (load("quadcopter", "empty").0, [0.0, 0.0, 0.5], 2),
    ];
    for (cfg, linear, axis) in robots {
        let moved = |speed_up: f64| {
            let mut cfg = cfg.clone();
            cfg.motors.speed_up = speed_up;
            let mut sim = Simulation::new(&cfg, &scene).unwrap();
            let from = position(&sim)[axis];
            drive(&mut sim, linear, 0.0, 0.6);
            position(&sim)[axis] - from
        };
        let name = &cfg.name;
        let usual = moved(0.0);
        assert!(usual > 0.1, "{name} moved only {usual} m");
        let slowly = moved(0.5);
        assert!(
            slowly < 0.6 * usual,
            "{name}: {slowly} m, not less than {usual} m"
        );
        // Quicker than it can speed up anyway changes little.
        let quickly = moved(50.0);
        assert!(
            (quickly - usual).abs() < 0.1 * usual,
            "{name}: {quickly} m, not {usual} m"
        );
    }
}

/// While the connection is broken, nothing arrives in either direction.
#[test]
fn a_broken_connection_loses_everything() {
    let mut sim = amr_with(Vec::new());
    sim.set_faults(Faults {
        outage_every: 2.0,
        outage_for: 1.0,
        ..Faults::default()
    });
    let forward = Command::Velocity(Twist {
        linear: [0.5, 0.0, 0.0],
        ..Twist::default()
    });
    let mut heard = [0; 2];
    // Until just before it works again, at 2 s.
    for _ in 0..2 * STEPS_PER_SECOND - 10 {
        let broken = sim.time() >= 1.0;
        if broken {
            // Lost on the way, so the robot stays.
            sim.command(&forward).unwrap();
        }
        if sim.step().is_some_and(|s| s.odom.is_some()) {
            heard[usize::from(broken)] += 1;
        }
    }
    assert!(heard[0] > 30, "{heard:?}");
    assert_eq!(heard[1], 0, "{heard:?}");
    let at = position(&sim);
    assert!(at[0].abs() < 0.02, "a lost command moved it to {at:?}");
}

/// Where the robot's odometry says it is, at its next message.
fn odometry(sim: &mut Simulation) -> [f64; 3] {
    (0..STEPS_PER_SECOND)
        .find_map(|_| sim.step().and_then(|s| s.odom))
        .expect("odometry")
        .pose
        .position
}

/// An IMU feels gravity and turns. A robot that is carried away moves, but its
/// wheels do not notice.
#[test]
fn an_imu_feels_turns_and_a_carried_robot_is_lost() {
    let (mut cfg, scene) = load("amr", "empty");
    if let RobotKind::Mobile(m) = &mut cfg.kind {
        m.imu = Some(Inertial::default());
    }
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    let turn = Command::Velocity(Twist {
        angular: [0.0, 0.0, 0.5],
        ..Twist::default()
    });
    let mut imu = None;
    for _ in 0..3 * STEPS_PER_SECOND {
        sim.command(&turn).unwrap();
        imu = sim.step().and_then(|s| s.imu).or(imu);
    }
    let imu = imu.expect("IMU readings");
    let up = imu.linear_acceleration[2];
    assert!((up - 9.81).abs() < 0.5, "felt {up} m/s² up");
    let rate = imu.angular_velocity[2];
    assert!((rate - 0.5).abs() < 0.1, "felt a turn of {rate} rad/s");

    let believed = odometry(&mut sim);
    let before = position(&sim);
    sim.carry([1.0, 0.0], 0.5);
    let moved = position(&sim)[0] - before[0];
    assert!((moved - 1.0).abs() < 0.05, "carried {moved} m");
    let now = odometry(&mut sim);
    assert!(distance(now, believed) < 0.1, "the wheels noticed: {now:?}");
}

/// The app stops simulating while nothing moves, so a parked robot must come
/// to rest, while people walking keep the scene going.
#[test]
fn a_parked_robot_comes_to_rest() {
    let (cfg, scene) = load("amr", "empty");
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    drive(&mut sim, [0.5, 0.0, 0.0], 0.0, 1.0);
    assert!(!sim.at_rest(), "it was driving");
    drive(&mut sim, [0.0; 3], 0.0, 3.0);
    let twist = sim.truth().twist;
    assert!(sim.at_rest(), "it still moves at {twist:?}");
    let (cfg, scene) = load("amr", "warehouse");
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    drive(&mut sim, [0.0; 3], 0.0, 3.0);
    assert!(!sim.at_rest(), "people walk in the warehouse");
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

/// With an IMU, the brain takes the turns from the gyro, and wheels that err
/// in their turns no longer lead it astray.
#[test]
fn a_robot_with_an_imu_crosses_the_warehouse() {
    let (mut cfg, scene) = load("amr", "warehouse");
    if let RobotKind::Mobile(m) = &mut cfg.kind {
        m.imu = Some(Inertial::default());
    }
    let mut run = Runner::new(&cfg, &scene).unwrap();
    run.sim.set_faults(Faults {
        drift: 0.05,
        ..Faults::default()
    });
    let goal = [10.0, 6.0, 0.0];
    let (state, hit) = run.run_to(Pose::at(goal), 120.0).unwrap();
    let at = position(&run.sim);
    assert_eq!(state, State::Reached, "ended at {at:?}");
    assert!(distance(at, goal) < 0.2, "ended at {at:?}");
    assert!(!hit, "touched an obstacle");
}

/// A robot that is carried away notices that what it sees does not fit its
/// map, finds where it stands, and goes on.
#[test]
fn a_carried_robot_finds_itself_again() {
    let (cfg, scene) = load("amr", "warehouse");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    // It looks around first, to have a map.
    for _ in 0..3 * STEPS_PER_SECOND {
        run.step().unwrap();
    }
    run.carry_now(&scene, 1.5);
    let goal = [10.0, 6.0, 0.0];
    let (state, _) = run.run_to(Pose::at(goal), 120.0).unwrap();
    let at = position(&run.sim);
    println!("carried: {state:?} at {at:?} after {:.1} s", run.sim.time());
    assert_eq!(
        state,
        State::Reached,
        "ended at {at:?}: {:?}",
        run.lead.brain.reason()
    );
    assert!(distance(at, goal) < 0.3, "ended at {at:?}");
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
    // The flange is no longer the last body: the gripper's fingers follow it.
    let got = sim
        .poses()
        .iter()
        .map(|(at, _)| at.map(f64::from))
        .min_by(|a, b| distance(*a, want.into()).total_cmp(&distance(*b, want.into())))
        .unwrap();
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
        assert_eq!(state, State::Reached, "{:?}", run.lead.brain.reason());
        assert!(!hit, "touched the wall");
    }
    // Inside the wall.
    assert_eq!(run.run_to(goal(0.3), 2.0).unwrap().0, State::Blocked);
    assert!(run.lead.brain.reason().unwrap().contains("obstacle"));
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

#[test]
fn arm_moves_a_box_with_its_gripper() {
    let (cfg, scene) = load("arm6", "workcell");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    // The scene's things come first: the floor, the table, then the red box.
    let red = |sim: &Simulation| sim.poses()[2].0.map(f64::from);
    let go = |p: [f64; 3]| Step::Go(Pose::at(p));
    let from = red(&run.sim);
    let to = [0.42, -0.05, from[2]];
    run_steps(
        &mut run,
        vec![
            go([from[0], from[1], 0.3]),
            go(from),
            Step::Grip(true),
            go([from[0], from[1], 0.3]),
            go([to[0], to[1], 0.3]),
            go([to[0], to[1], to[2] + 0.005]),
            Step::Grip(false),
            go([to[0], to[1], 0.3]),
        ],
        60.0,
    );
    // Let it settle on the table.
    for _ in 0..STEPS_PER_SECOND {
        run.sim.step();
    }
    let now = red(&run.sim);
    println!("the box went from {from:?} to {now:?}");
    assert!(distance(now, to) < 0.03, "the box is at {now:?}");
}

#[test]
fn an_arm_moves_its_tool_in_a_straight_line() {
    let (cfg, scene) = load("arm6", "workcell");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let down = |p: [f64; 3]| Pose {
        position: p,
        orientation: [0.0, 1.0, 0.0, 0.0],
    };
    run_steps(&mut run, vec![Step::Go(down([0.4, -0.2, 0.35]))], 30.0);
    run.lead.goals = vec![Step::Line(down([0.4, 0.2, 0.35]))].into();
    let mut path = Vec::new();
    for _ in 0..STEPS_PER_SECOND {
        run.step().unwrap();
        path = run.lead.brain.path();
        if !path.is_empty() {
            break;
        }
    }
    assert!(!path.is_empty(), "{:?}", run.lead.brain.reason());
    for &[x, y, z] in &path {
        let off = (x - 0.4).abs().max((z - 0.35).abs());
        assert!(off < 0.005 && (-0.205..0.205).contains(&y), "{x} {y} {z}");
    }
    for _ in 0..10 * STEPS_PER_SECOND {
        run.step().unwrap();
    }
    assert_eq!(
        run.lead.brain.state(),
        State::Reached,
        "{:?}",
        run.lead.brain.reason()
    );
}

#[test]
fn an_arm_without_a_gripper_says_so() {
    let (mut cfg, scene) = load("arm6", "workcell");
    if let RobotKind::Arm(a) = &mut cfg.kind {
        a.gripper = None;
    }
    let mut run = Runner::new(&cfg, &scene).unwrap();
    run.lead.goals = vec![Step::Grip(true)].into();
    for _ in 0..2 * STEPS_PER_SECOND {
        run.step().unwrap();
    }
    assert_eq!(run.lead.brain.state(), State::Blocked);
    assert!(run.lead.brain.reason().unwrap().contains("gripper"));
}

#[test]
fn a_blind_robot_with_a_bumper_finds_its_way_around_a_box() {
    let (_, mut scene) = load("amr", "empty");
    scene.start = [0.0, 0.0, 0.0];
    let text = "name = \"Bumper robot\"\n[type.mobile]\ndrive = \"differential\"\n\
                size = [0.34, 0.34, 0.1]\nmass = 3.5\nwheel_radius = 0.036\ntrack = 0.235\n\
                max_speed = 0.3\nmax_accel = 0.5\nmax_turn = 1.5\nbumper = true\n";
    let cfg = RobotConfig::parse(text).unwrap();
    // The brain does not know about the box: only the bumper can tell it.
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let mut boxed = scene.clone();
    boxed.boxes.push(robo_sim::scene::BoxItem {
        pos: [1.5, 0.0, 0.25],
        size: [0.4, 1.0, 0.5],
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
    });
    run.sim = Simulation::new(&cfg, &boxed).unwrap();
    let goal = [3.0, 0.0, 0.0];
    let (state, hit) = run.run_to(Pose::at(goal), 120.0).unwrap();
    let at = position(&run.sim);
    println!(
        "bumper robot: {state:?} at {at:?} after {:.1} s",
        run.sim.time()
    );
    assert!(hit, "it should have bumped into the box");
    assert_eq!(state, State::Reached, "ended at {at:?}");
    assert!(distance(at, goal) < 0.2, "ended at {at:?}");
}

#[test]
fn a_saved_map_tells_the_robot_where_it_stands() {
    let (cfg, mut scene) = load("amr", "warehouse");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let (state, _) = run.run_to(Pose::at([10.0, 6.0, 0.0]), 120.0).unwrap();
    assert_eq!(state, State::Reached);
    let file = std::env::temp_dir()
        .join(format!("robo-sim-map-{}", std::process::id()))
        .join("warehouse.yaml");
    run.lead.brain.map().unwrap().save(&file).unwrap();

    // The map as a scene: the robot drives back to the start in it.
    let mapped = Scene::from_map(
        &robo_brain::GridMap::load(&file).unwrap(),
        "Mapped warehouse",
        scene.start,
    );
    assert!(mapped.boxes.len() > 10, "{} walls", mapped.boxes.len());
    let mut practice = Runner::new(&cfg, &mapped).unwrap();
    let back = [-9.0, -5.0, 0.0];
    let (state, hit) = practice.run_to(Pose::at(back), 120.0).unwrap();
    assert_eq!(state, State::Reached, "in the scene of the map");
    assert!(!hit, "touched a wall of the map");

    // Somewhere else, turned, and without being told where.
    scene.start = [9.0, 6.5, 143.0];
    let mut run = Runner::new(&cfg, &scene).unwrap();
    run.lead.brain = robo_brain::make_brain(&cfg).unwrap();
    let map = robo_brain::GridMap::load(&file).unwrap();
    run.lead.brain.set_map(map);
    run.lead.brain.find_position();
    for _ in 0..3 * STEPS_PER_SECOND {
        run.step().unwrap();
    }
    std::fs::remove_dir_all(file.parent().unwrap()).unwrap();
    assert_ne!(
        run.lead.brain.state(),
        State::Locating,
        "{:?}",
        run.lead.brain.reason()
    );
    let found = run.lead.brain.pose().unwrap();
    let truth = run.sim.truth().pose;
    println!("found {:?}, really {:?}", found.position, truth.position);
    assert!(distance(found.position, truth.position) < 0.15);
    let turn = (found.yaw() - truth.yaw() + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
        - std::f64::consts::PI;
    assert!(turn.abs() < 0.05, "turned {turn}");
}

#[test]
fn cameras_and_3d_lidars_see_the_scene_but_not_the_robot() {
    let (cfg, mut scene) = load("amr", "empty");
    scene.start = [0.0, 0.0, 0.0];
    scene.boxes.push(robo_sim::scene::BoxItem {
        pos: [2.0, 0.0, 0.25],
        size: [0.2, 3.0, 0.5],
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
    });
    let sim = Simulation::new(&cfg, &scene).unwrap();
    let (camera, own) = cfg.camera();
    assert!(!own, "the file has no camera, so one is made up");
    let look = sim.look(&camera);
    let [w, h] = camera.size;
    assert_eq!((look.width, look.height), (w, h));
    assert_eq!((look.rgba.len(), look.depth.len()), (w * h * 4, w * h));
    let middle = look.depth[h / 2 * w + w / 2];
    let at = sim.truth().pose;
    assert!(
        (1.2..2.0).contains(&middle),
        "the middle is {middle} m away, from {at:?}"
    );
    // The top left looks over the box, at nothing.
    assert_eq!(look.depth[0], 0.0);
    // A camera that only sees colours measures nothing.
    let webcam = robo_msgs::Camera {
        depth: false,
        ..camera
    };
    let colours = sim.look(&webcam);
    assert_eq!(colours.rgba, look.rgba);
    assert!(colours.depth.is_empty() && colours.points.is_empty());
    let (lidar, own) = cfg.lidar_3d().unwrap();
    assert!(!own);
    let points = sim.sweep(&lidar);
    // About as far off as a real one's.
    let on_box = points.iter().filter(|p| (p[0] - 1.9).abs() < 0.06).count();
    assert!(on_box > 50, "{on_box} points on the box");
    let near = points.iter().filter(|p| p[0].hypot(p[1]) < 0.5).count();
    assert_eq!(near, 0, "the lidar saw the robot");
    // One that looks only forward measures only within its width.
    let ahead = robo_msgs::Lidar3d { fov: 70.0, ..lidar };
    let points = sim.sweep(&ahead);
    let on_box = points.iter().filter(|p| (p[0] - 1.9).abs() < 0.06).count();
    assert!(on_box > 50, "{on_box} points on the box ahead");
    let bearing = |p: &[f32; 3]| p[1].atan2(p[0]).to_degrees().abs();
    let wide = points.iter().filter(|p| bearing(p) > 36.0).count();
    assert_eq!(wide, 0, "a point beside its width");
}

/// A camera tells which named things it sees, and where in the picture.
#[test]
fn cameras_tell_named_things() {
    let named = |name: &str, x: f32| BoxItem {
        name: Some(name.into()),
        ..plain_box([x, 0.0, 0.25], [0.5, 0.5, 0.5])
    };
    let unnamed = plain_box([0.0, 2.0, 0.25], [0.5, 0.5, 0.5]);
    let sim = amr_with(vec![named("crate", 2.0), named("table", -2.0), unnamed]);
    let (cfg, _) = load("amr", "empty");
    let (camera, _) = cfg.camera();
    let look = sim.look(&camera);
    // The table is behind the robot.
    assert_eq!(look.things.len(), 1, "{:?}", look.things);
    let seen = &look.things[0];
    assert_eq!(seen.name, "crate");
    let [left, top, right, bottom] = seen.area;
    let middle = (left + right) / 2;
    let [w, h] = camera.size;
    assert!(middle.abs_diff(w / 2) <= 2, "at {:?}", seen.area);
    assert!(top < bottom && bottom <= h && seen.pixels > 100);
    let far = look.depth[(top + bottom) / 2 * w + middle];
    assert!((1.2..2.0).contains(&far), "the crate is {far} m away");
}

/// The brain lets a legged robot step sideways only if its file says so, and
/// only as fast as it allows. Most walk ahead and turn instead, as in their
/// makers' usual mode, even if they can step sideways when told to.
#[test]
fn legged_robots_step_sideways_only_if_they_may() {
    let (_, mut scene) = load("amr", "empty");
    scene.start = [0.0, 0.0, 0.0];
    for (can, plans) in [(0.6, false), (0.3, true)] {
        let allowed = if plans { can } else { 0.0 };
        let text = format!(
            "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.31, 0.4]\nmass = 15.0\n\
             max_speed = 1.0\nmax_accel = 1.0\nmax_turn = 1.5\nmax_sideways = {can}\n\
             plan_sideways = {plans}\n"
        );
        let cfg = RobotConfig::parse(&text).unwrap();
        let mut run = Runner::new(&cfg, &scene).unwrap();
        for _ in 0..STEPS_PER_SECOND / 2 {
            run.step().unwrap();
        }
        run.lead.brain.set_goal(Pose::at([0.0, 3.0, 0.0]));
        let mut sideways: f64 = 0.0;
        let mut last = run.sim.truth().pose;
        // Over quarter seconds, so that the gait's sway does not count.
        let dt = 0.25;
        for _ in 0..60 {
            for _ in 0..STEPS_PER_SECOND / 4 {
                run.step().unwrap();
            }
            let now = run.sim.truth().pose;
            let [dx, dy] = [0, 1].map(|i| now.position[i] - last.position[i]);
            let yaw = now.yaw();
            sideways = sideways.max((dy * yaw.cos() - dx * yaw.sin()).abs() / dt);
            last = now;
        }
        let at = position(&run.sim);
        assert!(distance(at, [0.0, 3.0, 0.0]) < 0.3, "{allowed}: at {at:?}");
        assert!(
            sideways <= allowed + 0.08,
            "{allowed}: {sideways} m/s sideways"
        );
    }
}

/// Every sample scene loads and builds, its places are on the floor, and a
/// wheeled robot has room where it starts and at every place.
#[test]
fn sample_scenes_have_room() {
    let samples = [
        ("amr", "warehouse"),
        ("arm6", "workcell"),
        ("amr", "office"),
        ("amr", "home"),
        ("amr", "hospital"),
        ("amr", "factory"),
        ("quadcopter", "drone_course"),
        ("amr", "inspection"),
        ("boat", "harbour"),
        ("amr", "hills"),
    ];
    for (robot, name) in samples {
        let (cfg, scene) = load(robot, name);
        Simulation::new(&cfg, &scene).unwrap();
        let half = scene.floor.map(|f| f / 2.0);
        for place in &scene.places {
            let [x, y, _] = place.at;
            let on = x.abs() < half[0] && y.abs() < half[1];
            assert!(on, "{name}: {} is off the floor", place.name);
        }
        if robot == "amr" {
            let [x, y, _] = scene.start;
            assert!(
                scene.clearance([x, y]) > 0.4,
                "{name}: no room at the start"
            );
            for place in &scene.places {
                let room = scene.clearance([place.at[0], place.at[1]]);
                assert!(room > 0.4, "{name}: no room at {}", place.name);
            }
        }
    }
}

/// A person has shoes, legs, arms, hands, a head and hair, for the view and
/// the sensors alike, and faces where it walks: its feet are side by side
/// across its way.
#[test]
fn people_have_legs_and_face_where_they_walk() {
    // Shoes, legs, sleeves, forearms and hands, then hips, body, neck, head
    // and hair.
    const PARTS: usize = 2 * 5 + 5;
    let (cfg, mut scene) = load("amr", "empty");
    let alone = Simulation::new(&cfg, &scene).unwrap().visuals().len();
    scene.cylinders.push(CylinderItem {
        pos: [3.0, 3.0, 0.9],
        radius: 0.25,
        height: 1.8,
        surface: Surface::Plain,
        mass: None,
        metal: false,
        color: None,
        name: Some("person".into()),
        person: true,
        walk_to: Some([3.0, 8.0]),
        speed: 1.0,
        walked: 0.0,
    });
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    assert_eq!(sim.visuals().len(), alone + PARTS);
    let before = sim.poses();
    for _ in 0..STEPS_PER_SECOND {
        sim.step();
    }
    // Only the person walks so far; the robot only settles.
    let mut moved: Vec<[f32; 3]> = (sim.poses().iter().zip(&before))
        .filter(|(now, then)| now.0[1] - then.0[1] > 0.5)
        .map(|(now, _)| now.0)
        .collect();
    assert_eq!(moved.len(), PARTS, "{moved:?}");
    let y = moved.iter().map(|p| p[1]).sum::<f32>() / PARTS as f32;
    assert!((3.7..4.3).contains(&y), "walked to y = {y}");
    // The lowest two are the shoes.
    moved.sort_by(|a, b| a[2].total_cmp(&b[2]));
    let apart = (moved[0][0] - moved[1][0]).abs();
    assert!(apart > 0.15, "the feet are {apart} m apart across the way");
}

/// Sound comes back from glass, light goes through it. A depth camera serves
/// as a narrow scanner, and a thermal camera feels people.
#[test]
fn range_sensors_depth_scanners_and_thermal_cameras() {
    let text = "name = \"Rover\"\n[type.mobile]\ndrive = \"differential\"\n\
        size = [0.7, 0.5, 0.25]\nmass = 45.0\nwheel_radius = 0.09\ntrack = 0.44\n\
        max_speed = 1.2\nmax_accel = 0.8\nmax_turn = 1.5\n\
        camera = { position = [0.3, 0.0, 0.3], scan = true }\n\
        thermal = { position = [0.3, 0.0, 0.3], fov = 120.0 }\n\
        ranges = [{ kind = \"ultrasonic\", position = [0.35, 0.0, 0.2] }, \
        { kind = \"time_of_flight\", position = [0.35, 0.0, 0.2] }]\n";
    let cfg = RobotConfig::parse(text).unwrap();
    let (_, mut scene) = load("amr", "empty");
    scene.start = [0.0, 0.0, 0.0];
    let glass = BoxItem {
        surface: Surface::Glass,
        ..plain_box([1.0, 0.0, 1.0], [0.1, 3.0, 2.0])
    };
    scene.boxes = vec![glass, plain_box([3.0, 0.0, 1.0], [0.1, 3.0, 2.0])];
    scene.cylinders.push(CylinderItem {
        pos: [0.8, -0.6, 0.9],
        radius: 0.25,
        height: 1.8,
        surface: Surface::Plain,
        mass: None,
        metal: false,
        color: None,
        name: None,
        person: true,
        walk_to: None,
        speed: 1.0,
        walked: 0.0,
    });
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    let (mut ranges, mut scan) = (Vec::new(), None);
    for _ in 0..STEPS_PER_SECOND {
        if let Some(s) = sim.step() {
            if !s.ranges.is_empty() {
                ranges = s.ranges;
            }
            scan = s.scan.or(scan);
        }
    }
    let [sonar, tof] = [0, 1].map(|i| ranges[i].range);
    assert!((0.5..0.7).contains(&sonar), "sonar: {sonar} m");
    assert!((2.4..2.8).contains(&tof), "time of flight: {tof} m");
    let scan = scan.expect("a scan from the depth camera");
    assert_eq!(scan.ranges.len(), 160);
    assert!((scan.angle_min + 35f32.to_radians()).abs() < 0.01);
    let ahead = scan.ranges[80];
    assert!(
        (2.5..2.8).contains(&ahead),
        "the depth camera's scan: {ahead} m"
    );
    let heat = sim.feel(cfg.thermal().unwrap());
    let warmest = heat.celsius.iter().copied().fold(0.0, f32::max);
    assert!(warmest > 30.0, "the person is {warmest} °C");
}

/// A robot whose only scanner is a 3D lidar scans all around with it, at the
/// lidar's height, so that it maps and avoids obstacles.
#[test]
fn a_3d_lidar_scans_for_a_robot_without_a_scanner() {
    let text = "name = \"Rover\"\n[type.mobile]\ndrive = \"differential\"\n\
        size = [0.7, 0.5, 0.25]\nmass = 45.0\nwheel_radius = 0.09\ntrack = 0.44\n\
        max_speed = 1.2\nmax_accel = 0.8\nmax_turn = 1.5\n\
        lidar_3d = { position = [0.0, 0.0, 0.4], rays = 360 }\n";
    let cfg = RobotConfig::parse(text).unwrap();
    assert!(cfg.lidar().is_some_and(|l| l.is_made()));
    let (_, mut scene) = load("amr", "empty");
    scene.start = [0.0, 0.0, 0.0];
    scene.boxes = vec![plain_box([2.0, 0.0, 1.0], [0.1, 3.0, 2.0])];
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    let mut scan = None;
    for _ in 0..STEPS_PER_SECOND {
        if let Some(s) = sim.step() {
            scan = s.scan.or(scan);
        }
    }
    let scan = scan.expect("a scan from the 3D lidar");
    assert_eq!(scan.ranges.len(), 360);
    // The wall's near side is 1.95 m ahead; behind is nothing.
    let ahead = scan.ranges[180];
    assert!((1.85..2.05).contains(&ahead), "ahead: {ahead} m");
    assert!(scan.ranges[0].is_infinite());
}

/// Each connected laser scanner scans: the first one for the brain, the
/// others by name. One that is not connected sends nothing.
#[test]
fn every_connected_scanner_scans() {
    let (cfg, scene) = load("amr_two_cameras", "empty");
    let listen = |cfg: &RobotConfig| {
        let mut sim = Simulation::new(cfg, &scene).unwrap();
        let mut seen = robo_msgs::Sensors::default();
        for _ in 0..STEPS_PER_SECOND / 2 {
            if let Some(s) = sim.step() {
                seen.update(s);
            }
        }
        seen
    };
    let both = listen(&cfg);
    let frame = both.scan.map(|s| s.header.frame_id);
    assert_eq!(frame.as_deref(), Some("laser"));
    assert_eq!(both.scans.len(), 1);
    assert_eq!(both.scans["back"].header.frame_id, "laser_back");
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let file = format!("{root}/robots/amr_two_cameras.toml");
    let text = std::fs::read_to_string(file).unwrap();
    let back = "name = \"back\"";
    let off = text.replace(back, &format!("{back}\nconnected = false"));
    let front = listen(&RobotConfig::parse(&off).unwrap());
    assert!(front.scan.is_some() && front.scans.is_empty());
    // Without the front one, the back one is the brain's.
    let ahead = "position = [0.30, 0.20, 0.20]";
    let off = text.replace(ahead, &format!("{ahead}\nconnected = false"));
    let cfg = RobotConfig::parse(&off).unwrap();
    assert_eq!(cfg.lidar().map(|l| l.name.as_str()), Some("back"));
    let back_only = listen(&cfg);
    assert!(back_only.scan.is_some() && back_only.scans.is_empty());
    // With neither, nothing comes.
    let off = off.replace(back, &format!("{back}\nconnected = false"));
    let none = listen(&RobotConfig::parse(&off).unwrap());
    assert!(none.scan.is_none() && none.scans.is_empty());
}

/// Two cameras give two pictures, each from where it is and the way it
/// looks: the front one sees the crate ahead, the rear one the table behind.
#[test]
fn two_cameras_give_two_pictures() {
    let (cfg, mut scene) = load("amr_two_cameras", "empty");
    scene.start = [0.0, 0.0, 0.0];
    let named = |name: &str, x: f32| BoxItem {
        name: Some(name.into()),
        ..plain_box([x, 0.0, 0.25], [0.5, 0.5, 0.5])
    };
    let boxes = [named("crate", 2.0), named("table", -2.0)];
    scene.boxes.extend(boxes);
    let sim = Simulation::new(&cfg, &scene).unwrap();
    let [front, rear] = [0, 1].map(|i| sim.look(&cfg.cameras()[i]));
    assert_eq!((front.width, rear.width), (160, 128));
    let names = |look: &robo_sim::Look| -> Vec<String> {
        look.things.iter().map(|t| t.name.clone()).collect()
    };
    assert_eq!(names(&front), ["crate"]);
    assert_eq!(names(&rear), ["table"]);
}

/// A person, made of legs, arms, a body and a head, is seen once, whole.
#[test]
fn a_person_is_seen_once() {
    let (cfg, mut scene) = load("amr_two_cameras", "empty");
    scene.start = [0.0, 0.0, 0.0];
    scene.cylinders.push(CylinderItem {
        pos: [3.0, 0.0, 0.9],
        radius: 0.25,
        height: 1.8,
        surface: Surface::Plain,
        mass: None,
        metal: false,
        color: None,
        name: Some("person".into()),
        person: true,
        walk_to: None,
        speed: 1.0,
        walked: 0.0,
    });
    let sim = Simulation::new(&cfg, &scene).unwrap();
    let look = sim.look(&cfg.cameras()[0]);
    let names: Vec<&str> = look.things.iter().map(|t| t.name.as_str()).collect();
    assert_eq!(names, ["person"]);
}
