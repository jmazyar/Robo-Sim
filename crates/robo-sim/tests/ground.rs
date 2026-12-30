//! Uneven ground, and arms that work with the robot that carries them: a
//! walking robot tilts with a ramp, steep ground is kept out of, an arm that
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
