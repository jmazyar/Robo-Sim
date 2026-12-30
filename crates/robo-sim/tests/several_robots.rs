//! Several robots in one scene: each with its own brain, and each seen by the
//! others' sensors.

use robo_brain::State;
use robo_msgs::{Command, LaserScan, Pose, RobotConfig, Twist, Words};
use robo_sim::scene::{BoxItem, Surface};
use robo_sim::suite::{Goal, Suite};
use robo_sim::{MOST_ROBOTS, Runner, STEPS_PER_SECOND, Scene, Simulation};

fn load(robot: &str, scene: &str) -> (RobotConfig, Scene) {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    (
        RobotConfig::load(format!("{root}/robots/{robot}.toml")).unwrap(),
        Scene::load(format!("{root}/scenes/{scene}.toml")).unwrap(),
    )
}

/// How far apart `a` and `b` are on the floor.
fn apart(a: [f64; 2], b: [f64; 3]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// Where the rays of `scan` hit, on the floor, from a scanner in the middle
/// of a robot that stands at `at`.
fn hits(scan: &LaserScan, at: &Pose) -> Vec<[f64; 2]> {
    let yaw = at.yaw();
    let [x, y, _] = at.position;
    (scan.ranges.iter().enumerate())
        .filter(|(_, r)| r.is_finite())
        .map(|(k, r)| {
            let a = scan.angle_min + k as f32 * scan.angle_increment;
            let (a, r) = (yaw + f64::from(a), f64::from(*r));
            [x + r * a.cos(), y + r * a.sin()]
        })
        .collect()
}

#[test]
fn a_robot_is_added_after_the_first() {
    let (cfg, scene) = load("amr", "empty");
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    assert_eq!(sim.robots(), 1);
    let alone = sim.visuals().len();
    assert_eq!(sim.add_robot(&cfg, [2.0, 1.0, 90.0]).unwrap(), 1);
    assert_eq!(sim.robots(), 2);
    // Where it was put, facing as it was told.
    let at = sim.truth_of(1).pose;
    assert!(apart([2.0, 1.0], at.position) < 0.01, "at {at:?}");
    assert!((at.yaw() - std::f64::consts::FRAC_PI_2).abs() < 0.01);
    // The first robot's shapes stay where they were, and the new robot's
    // follow them.
    let (first, second) = (sim.robot_shapes_of(0), sim.robot_shapes_of(1));
    assert_eq!(first, sim.robot_shapes());
    assert_eq!(first.end, alone);
    assert_eq!(second.start, first.end);
    assert_eq!(second.len(), first.len());
    assert_eq!(second.end, sim.visuals().len());
    assert_eq!(sim.poses().len(), sim.visuals().len());
}

#[test]
fn a_scene_takes_a_few_robots() {
    let (cfg, scene) = load("amr", "empty");
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    for i in 1..MOST_ROBOTS {
        // In rows of eight, 2 m apart, all on the floor.
        let x = 2.0 * (i % 8) as f32 - 7.0;
        let y = 2.0 * (i / 8) as f32 + 3.0;
        assert_eq!(sim.add_robot(&cfg, [x, y, 0.0]).unwrap(), i);
    }
    assert!(sim.add_robot(&cfg, [0.0, -5.0, 0.0]).is_err());
    assert_eq!(sim.robots(), MOST_ROBOTS);
}

/// Many robots' scanners scan at once, on several threads: two runs of
/// the same robots measure the same, ray for ray.
#[test]
fn many_robots_scan_the_same_every_time() {
    let (cfg, scene) = load("amr", "empty");
    let run = || {
        let mut sim = Simulation::new(&cfg, &scene).unwrap();
        for i in 1..MOST_ROBOTS {
            let x = 2.0 * (i % 8) as f32 - 7.0;
            let y = 2.0 * (i / 8) as f32 + 3.0;
            sim.add_robot(&cfg, [x, y, 0.0]).unwrap();
        }
        let mut scans = Vec::new();
        for _ in 0..STEPS_PER_SECOND / 4 {
            let all = sim.step_all().into_iter().flatten();
            scans.extend(all.filter_map(|s| s.scan).map(|s| s.ranges));
        }
        scans
    };
    let first = run();
    assert_eq!(first.len(), 2 * MOST_ROBOTS);
    assert!(first == run());
}

/// A robot that has had nothing to do for a while rests: its scanner scans
/// once a second, and sends its last scan again in between, which its brain
/// trusts. Given a goal, it scans as before and gets there.
#[test]
fn a_robot_that_rests_scans_less_until_it_has_a_goal() {
    let (cfg, mut scene) = load("amr", "empty");
    scene.start = [0.0, 0.0, 0.0];
    // A wall to see.
    scene.boxes.push(BoxItem {
        pos: [3.0, 0.0, 0.5],
        size: [0.2, 6.0, 1.0],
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
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let mut scans = Vec::new();
    for _ in 0..4 * STEPS_PER_SECOND {
        if let Some(scan) = run.step().unwrap().and_then(|s| s.scan) {
            scans.push(scan);
        }
    }
    // Ten a second all along, each stamped anew.
    assert_eq!(scans.len(), 40);
    let stamp = |s: &LaserScan| s.header.stamp.secs();
    assert!(scans.windows(2).all(|w| stamp(&w[1]) > stamp(&w[0])));
    // Each one new at first; in the last second, while it rested, few.
    let new = |scans: &[LaserScan]| {
        let pairs = scans.windows(2);
        pairs.filter(|w| w[0].ranges != w[1].ranges).count()
    };
    assert_eq!(new(&scans[..10]), 9);
    let rested = new(&scans[30..]);
    assert!(rested <= 1, "{rested} new scans");
    assert_eq!(run.lead.brain.state(), State::Idle);
    // It goes as soon as it is told.
    let (state, hit) = run.run_to(Pose::at([1.5, -1.0, 0.0]), 20.0).unwrap();
    assert_eq!(state, State::Reached);
    assert!(!hit);
}

/// The robots' laser scanners see each other, though not themselves.
#[test]
fn robots_see_each_other() {
    let (cfg, scene) = load("amr", "empty");
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    sim.add_robot(&cfg, [2.0, 0.0, 90.0]).unwrap();
    let mut scans = [None, None];
    for _ in 0..STEPS_PER_SECOND / 2 {
        let all = sim.step_all();
        assert_eq!(all.len(), 2);
        for (scan, seen) in scans.iter_mut().zip(all) {
            if let Some(new) = seen.and_then(|s| s.scan) {
                *scan = Some(new);
            }
        }
    }
    let [first, second] = scans.map(|s| s.expect("no scan"));
    let (a, b) = (sim.truth_of(0).pose, sim.truth_of(1).pose);
    let near = |scan: &LaserScan, at: &Pose, other: &Pose| {
        let nearest = (hits(scan, at).into_iter())
            .map(|p| apart(p, other.position))
            .fold(f64::INFINITY, f64::min);
        nearest < 0.3
    };
    assert!(near(&first, &a, &b), "the first does not see it");
    assert!(near(&second, &b, &a), "it does not see the first");
}

/// Robots take room: one is not put down on another.
#[test]
fn a_robot_is_not_put_onto_another() {
    let (cfg, scene) = load("amr", "empty");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    run.add_robot(&cfg, &scene, [2.0, 1.0, 0.0]).unwrap();
    for _ in 0..10 {
        run.step().unwrap();
    }
    assert!(!run.put([2.0, 1.0], 0.0, false), "another robot is there");
    assert!(run.put([-2.0, -1.0], 0.0, false), "nothing stands there");
    let at = run.sim.truth().pose.position;
    assert!(apart([-2.0, -1.0], at) < 0.01, "at {at:?}");
}

/// Each robot's brain takes it to its own goal.
#[test]
fn two_robots_reach_their_goals() {
    let (cfg, scene) = load("amr", "empty");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let other = run.add_robot(&cfg, &scene, [0.0, 3.0, 0.0]).unwrap();
    assert_eq!(run.pilot(other).robot(), other);
    // Let them settle and look around first.
    for _ in 0..STEPS_PER_SECOND / 2 {
        run.step().unwrap();
    }
    let goals = [[3.0, 0.0, 0.0], [3.0, 3.0, 0.0]];
    run.lead.brain.set_goal(Pose::at(goals[0]));
    run.pilot_mut(other).brain.set_goal(Pose::at(goals[1]));
    let reached = |run: &Runner, i| run.pilot(i).brain.state() == State::Reached;
    let end = run.sim.time() + 60.0;
    while run.sim.time() < end && !(reached(&run, 0) && reached(&run, other)) {
        run.step().unwrap();
    }
    for (i, goal) in goals.into_iter().enumerate() {
        let at = run.sim.truth_of(i).pose.position;
        let why = run.pilot(i).brain.reason();
        assert!(reached(&run, i), "robot {i} at {at:?}: {why:?}");
        assert!(apart([goal[0], goal[1]], at) < 0.3, "robot {i} at {at:?}");
    }
}

/// One robot alone moves the same, whichever way it is stepped.
#[test]
fn a_lone_robot_steps_the_same_both_ways() {
    let (cfg, scene) = load("amr", "empty");
    let mut one = Simulation::new(&cfg, &scene).unwrap();
    let mut all = Simulation::new(&cfg, &scene).unwrap();
    one.set_seed(7);
    all.set_seed(7);
    let go = Command::Velocity(Twist {
        linear: [0.5, 0.0, 0.0],
        angular: [0.0, 0.0, 0.3],
    });
    for _ in 0..2 * STEPS_PER_SECOND {
        one.command(&go).unwrap();
        all.command_to(0, &go).unwrap();
        let seen = all.step_all();
        assert_eq!(seen.len(), 1);
        let (a, b) = (one.step(), seen.into_iter().next().flatten());
        assert_eq!(a.and_then(|s| s.odom), b.and_then(|s| s.odom));
    }
    assert_eq!(one.truth().pose, all.truth_of(0).pose);
}

/// Stepping every robot gives what each one measured, the first one first.
#[test]
fn a_runner_steps_every_robot() {
    let (cfg, scene) = load("amr", "empty");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    run.add_robot(&cfg, &scene, [0.0, -3.0, 0.0]).unwrap();
    let mut odoms = [0; 2];
    for _ in 0..STEPS_PER_SECOND / 4 {
        let all = run.step_all().unwrap();
        assert_eq!(all.len(), 2);
        for (count, seen) in odoms.iter_mut().zip(&all) {
            *count += usize::from(seen.as_ref().is_some_and(|s| s.odom.is_some()));
        }
    }
    assert!(odoms[0] > 0);
    assert_eq!(odoms[0], odoms[1]);
}

/// The AMR without its laser scanner: it sees nothing coming, and knows of
/// other robots only from where the simulation says they are.
fn blind_amr() -> RobotConfig {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let file = format!("{root}/robots/amr.toml");
    let text = std::fs::read_to_string(file).unwrap();
    let blind: Vec<&str> = text.lines().filter(|l| !l.starts_with("lidar")).collect();
    RobotConfig::parse(&blind.join("\n")).unwrap()
}

/// Two robots that drive at each other plan around each other, and pass
/// without touching.
#[test]
fn two_robots_cross_paths_without_touching() {
    let (_, mut scene) = load("amr", "empty");
    let cfg = blind_amr();
    scene.start = [-3.0, 0.0, 0.0];
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let other = run.add_robot(&cfg, &scene, [3.0, 0.3, 180.0]).unwrap();
    for _ in 0..STEPS_PER_SECOND / 2 {
        run.step().unwrap();
    }
    let goals = [[4.0, 0.0, 0.0], [-4.0, 0.3, 0.0]];
    run.lead.brain.set_goal(Pose::at(goals[0]));
    run.pilot_mut(other).brain.set_goal(Pose::at(goals[1]));
    let reached = |run: &Runner, i| run.pilot(i).brain.state() == State::Reached;
    let end = run.sim.time() + 40.0;
    while run.sim.time() < end && !(reached(&run, 0) && reached(&run, other)) {
        run.step().unwrap();
        assert!(!run.sim.robot_touches_obstacle_of(0), "they touched");
    }
    // Each passed the other on its way.
    for (i, goal) in goals.into_iter().enumerate() {
        let at = run.sim.truth_of(i).pose.position;
        let why = run.pilot(i).brain.reason();
        assert!(reached(&run, i), "robot {i} at {at:?}: {why:?}");
        assert!(apart([goal[0], goal[1]], at) < 0.3, "robot {i} at {at:?}");
    }
}

/// An arm added beside the first robot keeps clear of what stands around
/// its own base, not around the first robot's start.
#[test]
fn an_added_arm_knows_what_is_around_it() {
    let (amr, _) = load("amr", "empty");
    let (arm, _) = load("arm6", "empty");
    let text = "name = \"Bench\"\nfloor = [10.0, 10.0]\n\
                [[box]]\npos = [2.5, 0.3, 0.2]\nsize = [0.3, 0.04, 0.4]\n";
    let scene = Scene::parse(text).unwrap();
    let mut run = Runner::new(&amr, &scene).unwrap();
    let near = run.add_robot(&arm, &scene, [2.0, 0.0, 0.0]).unwrap();
    let far = run.add_robot(&arm, &scene, [-2.0, 0.0, 0.0]).unwrap();
    for _ in 0..STEPS_PER_SECOND / 2 {
        run.step().unwrap();
    }
    // Pointing down, in front of the arm's base, where the near one has a
    // thin wall.
    let goal = Pose {
        position: [0.45, 0.3, 0.25],
        orientation: [0.0, 1.0, 0.0, 0.0],
    };
    let free = run.pilot(far).brain.joints_for(&goal);
    assert!(free.is_ok(), "{free:?}");
    let blocked = run.pilot(near).brain.joints_for(&goal);
    assert!(blocked.is_err(), "the box is there");
}

/// A test suite can have more robots, each with its own goals. The run
/// succeeds when every robot reached all of them.
#[test]
fn a_suite_runs_several_robots() {
    let text = "name = \"Two\"\nrobot = \"amr.toml\"\nscene = \"empty.toml\"\n\
                goals = [[3.0, 0.0, 0.0]]\n[[other]]\nname = \"helper\"\n\
                goals = [[3.0, 3.0, 0.0], { say = \"done\" }]\n";
    let mut suite: Suite = toml::from_str(text).unwrap();
    // The other robot's file is beside the suite's robot.
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    suite.robot = format!("{root}/robots/amr.toml").into();
    suite.runs = 1;
    let scene = "name = \"Two\"\nfloor = [20.0, 20.0]\n\
                 [[robot]]\nname = \"helper\"\nfile = \"amr\"\nstart = [0.0, 3.0, 0.0]\n";
    let scene = Scene::parse(scene).unwrap();
    let (cfg, _) = load("amr", "empty");
    let out = suite.run(&cfg, &scene, 1).unwrap();
    assert!(out.success, "{:?}", out.problem);
    assert_eq!(out.goals_reached, 3);
    // A goal that the other robot cannot reach fails the run, and says so.
    let find = Words::new("unicorn").unwrap();
    suite.others[0].goals = vec![Goal::Find { find }];
    let out = suite.run(&cfg, &scene, 1).unwrap();
    let problem = out.problem.unwrap_or_default();
    assert_eq!(problem, "robot 'helper': found no 'unicorn'");
    // Not in the scene, it needs a file and a start.
    suite.others[0].name = "stranger".into();
    assert!(suite.run(&cfg, &scene, 1).is_err());
}

/// Each robot's sensors can measure from outside, each with what comes for
/// it: a live picture and scan for the second robot leave the first's alone.
#[test]
fn live_measurements_go_to_their_own_robot() {
    let (cfg, scene) = load("amr", "empty");
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    sim.add_robot(&cfg, [2.0, 0.0, 90.0]).unwrap();
    let (camera, _) = cfg.camera();
    let lidar = cfg.lidars()[0].name.clone();
    let live = robo_sim::Live::default();
    let frame = robo_sim::live::Frame {
        width: 2,
        height: 2,
        rgba: [9, 8, 7, 255].repeat(4),
    };
    let scan = LaserScan {
        ranges: vec![0.5; 360],
        ..Default::default()
    };
    live.edit(|f| {
        f.set_picture_of(1, &camera.name, Some(std::sync::Arc::new(frame)));
        f.set_scan_of(1, &lidar, Some(scan));
    });
    sim.set_live(Some(live));
    assert!(sim.is_live_of(1, &camera) && !sim.is_live_of(0, &camera));
    let [first, second] = [0, 1].map(|i| sim.look_of(i, &camera));
    assert!(second.rgba.chunks(4).all(|p| p == [9, 8, 7, 255]));
    assert!(second.things.is_empty());
    assert_ne!(first.rgba, second.rgba);
    let mut scans = [None, None];
    for _ in 0..STEPS_PER_SECOND / 2 {
        for (kept, seen) in scans.iter_mut().zip(sim.step_all()) {
            if let Some(new) = seen.and_then(|s| s.scan) {
                *kept = Some(new);
            }
        }
    }
    let [first, second] = scans.map(|s| s.expect("no scan"));
    assert!(second.ranges.iter().all(|r| *r == 0.5));
    assert!(first.ranges.iter().any(|r| *r != 0.5));
}
