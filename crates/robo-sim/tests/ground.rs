//! Uneven ground, and arms that work with the robot that carries them: a
//! walking robot tilts with a ramp, steep ground is kept out of, each robot
//! by its own `max_slope`, robots start on hillsides, 2D laser scanners do
//! not take gentle hillsides for walls, heights come from a picture, an arm that
//! cannot reach a point from where the robot stands has the robot drive up to
//! it first, every arm folds into its pose "stow", and an arm refuses what is
//! too heavy for it.

use robo_brain::State;
use robo_brain::kinematics::Chain;
use robo_msgs::{Command, Pose, RobotConfig, RobotKind, STOW_POSE, Step, Twist, Words};
use robo_sim::{Runner, STEPS_PER_SECOND, Scene, Simulation};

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

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}

/// How far up from level the robot's front points, in degrees.
fn pitch(sim: &Simulation) -> f64 {
    let [x, y, z, w] = sim.truth().pose.orientation;
    (2.0 * (x * z - w * y)).clamp(-1.0, 1.0).asin().to_degrees()
}

/// Steps until the steps are all done, or one failed, for at most
/// `seconds`.
fn finish(run: &mut Runner, steps: Vec<Step>, seconds: f64) {
    run.lead.goals = steps.into();
    let end = run.sim.time() + seconds;
    while run.sim.time() < end {
        run.step().unwrap();
        if run.lead.failed.is_some() || (run.lead.goals.is_empty() && run.done()) {
            return;
        }
    }
    panic!(
        "not done in time: {:?} {:?}",
        run.lead.brain.state(),
        run.lead.brain.reason()
    );
}

/// A robot dog walks up a ramp of 10°: its body tilts with it, and is
/// higher at the top.
#[test]
fn a_dog_walks_up_a_ramp_with_its_body_tilted() {
    let dog = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.31, 0.4]\nmass = 15.0\n\
               max_speed = 1.0\nmax_accel = 1.0\nmax_turn = 1.5\n";
    let cfg = RobotConfig::parse(dog).unwrap();
    let height = 4.0 * 10f32.to_radians().tan();
    let scene = format!(
        "name = \"Ramp\"\nfloor = [20.0, 20.0]\n\
         [[ramp]]\nat = [1.0, 0.0]\nlength = 4.0\nwidth = 2.0\nheight = {height}\n"
    );
    let mut sim = Simulation::new(&cfg, &Scene::parse(&scene).unwrap()).unwrap();
    let start = sim.truth().pose.position;
    let ahead = Command::Velocity(Twist {
        linear: [0.4, 0.0, 0.0],
        ..Twist::default()
    });
    for _ in 0..7 * STEPS_PER_SECOND {
        sim.command(&ahead).unwrap();
        sim.step();
    }
    let at = sim.truth().pose.position;
    assert!(at[0] > 2.3 && at[0] < 4.5, "it walked to {at:?}");
    assert!(at[2] - start[2] > 0.2, "it did not climb: {at:?}");
    let tilt = pitch(&sim);
    assert!((tilt - 10.0).abs() < 3.0, "its body is pitched {tilt}°");
    // Back on level ground, it is level again.
    let mut sim = Simulation::new(&cfg, &Scene::parse(&scene).unwrap()).unwrap();
    for _ in 0..STEPS_PER_SECOND {
        sim.step();
    }
    let level = pitch(&sim);
    assert!(level.abs() < 1.0, "pitched {level}° on the floor");
}

/// The steep mound of the hills is kept out of, the gentle hill is not, and
/// a goal on the mound is blocked.
#[test]
fn steep_ground_is_blocked_on_the_map() {
    let (cfg, scene) = load("amr", "hills");
    let areas = scene.keep_out();
    let inside = |p: [f64; 2]| {
        let within = |a: &[f64; 4]| (0..2).all(|k| (p[k] - a[k]).abs() <= a[k + 2] / 2.0);
        areas.iter().any(within)
    };
    assert!(inside([-4.0, 5.0]), "the mound is open: {areas:?}");
    assert!(!inside([4.0, -2.0]), "the gentle hill is kept out of");
    assert!(!inside([-10.0, -6.0]), "the start is kept out of");
    let mut run = Runner::new(&cfg, &scene).unwrap();
    run.lead.goals = vec![Step::Go(Pose::at([-4.0, 5.0, 0.0]))].into();
    for _ in 0..3 * STEPS_PER_SECOND {
        run.step().unwrap();
    }
    assert_eq!(run.lead.brain.state(), State::Blocked);
}

/// Each robot keeps out of the ground too steep for it: its own
/// `max_slope`.
#[test]
fn each_robot_keeps_out_of_ground_too_steep_for_it() {
    let (mut cfg, scene) = load("amr", "hills");
    let kept = |cfg: &RobotConfig, p: [f64; 2]| {
        let within = |a: &[f64; 4]| (0..2).all(|k| (p[k] - a[k]).abs() <= a[k + 2] / 2.0);
        scene.keep_out_for(cfg).iter().any(within)
    };
    assert!(kept(&cfg, [-4.0, 5.0]), "20° by default");
    assert!(!kept(&cfg, [4.0, -2.0]));
    set_max_slope(&mut cfg, 60.0);
    assert!(!kept(&cfg, [-4.0, 5.0]), "a climber goes up the mound");
    set_max_slope(&mut cfg, 5.0);
    assert!(kept(&cfg, [4.0, -4.0]), "too steep at 5°");
}

fn set_max_slope(cfg: &mut RobotConfig, degrees: f64) {
    match &mut cfg.kind {
        RobotKind::Mobile(m) => m.max_slope = degrees,
        RobotKind::Legged(l) => l.max_slope = degrees,
        _ => panic!("not a robot that drives or walks"),
    }
}

/// A robot dog that starts on the side of the gentle hill stands on it,
/// tilted as it slopes, from the start, and stays there.
#[test]
fn a_robot_starts_on_a_hillside() {
    let dog = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.31, 0.4]\nmass = 15.0\n\
               max_speed = 1.0\nmax_accel = 1.0\nmax_turn = 1.5\n";
    let cfg = RobotConfig::parse(dog).unwrap();
    let (_, mut scene) = load("amr", "hills");
    // Facing up the hill, where it rises about 11°.
    scene.start = [4.0, -5.0, 90.0];
    let hill = scene.terrain.as_ref().unwrap();
    let ground = hill.height_at([4.0, -5.0]).unwrap();
    assert!(ground > 0.5, "the hill is {ground} m high there");
    let mut sim = Simulation::new(&cfg, &scene).unwrap();
    for seconds in [0, 1] {
        for _ in 0..seconds * STEPS_PER_SECOND {
            sim.step();
        }
        let at = sim.truth().pose.position;
        let low = f64::from(ground) - 0.1;
        assert!(at[2] > low, "{seconds} s: it is at {at:?}");
        let tilt = pitch(&sim);
        assert!((tilt - 11.0).abs() < 3.0, "{seconds} s: pitched {tilt}°");
    }
}

/// What the first 2D laser scanner of a robot made from `cfg` measures
/// straight ahead, at the foot of the gentle hill and facing up it.
fn ahead_of_the_hill(cfg: &RobotConfig) -> f32 {
    let (_, mut scene) = load("amr", "hills");
    scene.start = [4.0, -9.5, 90.0];
    let sim = Simulation::new(cfg, &scene).unwrap();
    let lidar = cfg.lidars()[0].clone();
    assert_eq!(lidar.rays, 360, "ray 180 points ahead");
    let ranges = sim.ranges_now_of(0, &lidar);
    let ahead = &ranges[175..=185];
    ahead.iter().copied().fold(f32::INFINITY, f32::min)
}

/// A hillside that the robot drives up is no wall to its 2D laser scanner;
/// to a robot that cannot drive up it, it is.
#[test]
fn a_gentle_hillside_is_no_wall_to_a_laser_scanner() {
    let (mut cfg, _) = load("amr", "hills");
    let gentle = ahead_of_the_hill(&cfg);
    set_max_slope(&mut cfg, 5.0);
    let steep = ahead_of_the_hill(&cfg);
    assert!(steep < 8.0, "the hill was not seen: {steep}");
    assert!(gentle > steep + 1.0, "the hill is a wall at {gentle} m");
}

/// A scene's heights come from a picture next to it, which saving the scene
/// keeps, instead of the heights.
#[test]
fn heights_come_from_a_picture_next_to_the_scene() {
    let name = format!("robo-sim-heights-{}", std::process::id());
    let dir = std::env::temp_dir().join(name);
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    // A slope from black at the lowest x to white at the highest.
    let grey: Vec<u8> = (0..4 * 4).map(|k| (k % 4 * 85) as u8).collect();
    let picture = image::GrayImage::from_raw(4, 4, grey).unwrap();
    picture.save(dir.join("slope.png")).unwrap();
    let text = "name = \"Slope\"\nfloor = [10.0, 10.0]\n\
                [terrain]\nsize = [6.0, 6.0]\nimage = \"slope.png\"\nheight = 0.6\n";
    std::fs::write(dir.join("slope.toml"), text).unwrap();
    let scene = Scene::load(dir.join("slope.toml")).unwrap();
    let ground = scene.terrain.as_ref().unwrap();
    assert_eq!(ground.cells, [4, 4]);
    assert_eq!(ground.height_at([-3.0, 0.0]), Some(0.0));
    assert!((ground.height_at([3.0, 0.0]).unwrap() - 0.6).abs() < 1e-5);
    scene.save(&dir.join("again.toml")).unwrap();
    let saved = std::fs::read_to_string(dir.join("again.toml")).unwrap();
    assert!(saved.contains("image = \"slope.png\""), "{saved}");
    assert!(!saved.contains("heights"), "{saved}");
    let again = Scene::load(dir.join("again.toml")).unwrap();
    assert_eq!(again.terrain.unwrap().heights, ground.heights);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A point 3 m ahead is too far for the arm: the robot drives up to it,
/// and then the arm reaches it.
#[test]
fn the_robot_drives_up_to_a_point_that_its_arm_cannot_reach() {
    let (cfg, mut scene) = load("amr_arm", "empty");
    scene.start = [0.0, 0.0, 0.0];
    let mut run = Runner::new(&cfg, &scene).unwrap();
    for _ in 0..STEPS_PER_SECOND {
        run.step().unwrap();
    }
    let from = run.sim.truth().pose.position;
    let goal = [3.0, 0.5, 0.6];
    finish(&mut run, vec![Step::Line(Pose::at(goal))], 60.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let tip = run.sim.tool_point().expect("an arm");
    assert!(distance(tip, goal) < 0.03, "the tool is at {tip:?}");
    let drove = distance(run.sim.truth().pose.position, from);
    assert!(drove > 1.5, "the robot drove {drove} m");
}

/// The arm that a robot carries.
fn carried(cfg: &RobotConfig) -> robo_msgs::Arm {
    cfg.carried_arm().expect("an arm").clone()
}

/// How far the joints of the arm, whose kinematics are `chain`, are from
/// `want`, at most, in rad.
fn off(run: &Runner, chain: &Chain, want: &[f64]) -> f64 {
    let joints = run.sim.arm_joints_of(0, 0).expect("an arm");
    let names = chain.limits.iter().map(|l| l.name.as_str());
    let now = joints.positions_of(names).expect("the arm's joints");
    let pairs = now.iter().zip(want);
    pairs.map(|(a, b)| (a - b).abs()).fold(0.0, f64::max)
}

/// Every arm folds into its pose "stow", worked out from its joints, and
/// one with `stow_to_drive` folds before the robot drives.
#[test]
fn the_arm_stows() {
    let (mut cfg, mut scene) = load("amr_arm", "empty");
    scene.start = [0.0, 0.0, 0.0];
    let arm = carried(&cfg);
    assert!(arm.pose(STOW_POSE).is_none(), "the file gives it already");
    let chain = Chain::of(&arm).unwrap();
    let stow = robo_brain::reach::stow(&arm, &chain);
    assert_eq!(stow.len(), arm.home.len());
    let mut run = Runner::new(&cfg, &scene).unwrap();
    let words = Words::new(STOW_POSE).unwrap();
    finish(&mut run, vec![Step::Pose(words)], 20.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let away = off(&run, &chain, &stow);
    assert!(away < 0.03, "{away} rad from stowed");

    let RobotKind::Mobile(m) = &mut cfg.kind else {
        panic!("a wheeled robot");
    };
    if let Some(a) = &mut m.arm {
        a.stow_to_drive = true;
    }
    let mut run = Runner::new(&cfg, &scene).unwrap();
    finish(&mut run, vec![Step::Go(Pose::at([1.5, 0.0, 0.0]))], 30.0);
    assert!(run.lead.failed.is_none(), "{:?}", run.lead.failed);
    let away = off(&run, &chain, &stow);
    assert!(away < 0.03, "{away} rad from stowed");
    let at = run.sim.truth().pose.position;
    assert!(distance(at, [1.5, 0.0, at[2]]) < 0.3, "it is at {at:?}");
}

/// A box heavier than the arm lifts stays where it is, and the tool says
/// why.
#[test]
fn a_too_heavy_box_is_refused() {
    let (mut cfg, scene) = load("arm6", "workcell");
    if let RobotKind::Arm(a) = &mut cfg.kind {
        a.payload = Some(0.01);
    }
    let mut run = Runner::new(&cfg, &scene).unwrap();
    // The scene's things come first: the floor, the table, then the red box.
    let red = |sim: &Simulation| sim.poses()[2].0.map(f64::from);
    let go = |p: [f64; 3]| Step::Go(Pose::at(p));
    let from = red(&run.sim);
    let steps = vec![
        go([from[0], from[1], 0.3]),
        go(from),
        Step::Grip(true),
        go([from[0], from[1], 0.3]),
    ];
    finish(&mut run, steps, 60.0);
    let note = run.sim.tool().and_then(|t| t.note).unwrap_or_default();
    assert!(note.contains("the arm lifts up to"), "{note}");
    let now = red(&run.sim);
    assert!(distance(now, from) < 0.03, "the box went to {now:?}");
}
