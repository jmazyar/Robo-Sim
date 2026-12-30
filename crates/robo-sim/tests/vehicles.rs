//! More kinds of vehicles: cars that steer, robots on tracks, boats on the
//! scene's water, and drones in the wind.

use robo_brain::State;
use robo_msgs::{Command, Pose, RobotConfig, Twist};
use robo_sim::{Runner, STEPS_PER_SECOND, Scene, Simulation};

fn root() -> &'static str {
    concat!(env!("CARGO_MANIFEST_DIR"), "/../..")
}

fn robot_file(name: &str) -> String {
    std::fs::read_to_string(format!("{}/robots/{name}.toml", root())).unwrap()
}

fn scene(more: &str) -> Scene {
    Scene::parse(&format!("name = \"Yard\"\nfloor = [20.0, 20.0]\n{more}")).unwrap()
}

fn run_for(sim: &mut Simulation, seconds: f64) {
    for _ in 0..(seconds * f64::from(STEPS_PER_SECOND)) as u32 {
        sim.step();
    }
}

/// Tells the robot a constant velocity for some seconds.
fn drive(sim: &mut Simulation, linear: [f64; 3], turn: f64, seconds: f64) {
    for _ in 0..(seconds * f64::from(STEPS_PER_SECOND)) as u32 {
        sim.command(&Command::Velocity(Twist {
            linear,
            angular: [0.0, 0.0, turn],
        }))
        .unwrap();
        sim.step();
    }
}

/// The angle from `a` to `b`, from -π to π.
fn turned(a: f64, b: f64) -> f64 {
    let d = b - a;
    d.sin().atan2(d.cos())
}

const CAR: &str = "name = \"Car\"\n[type.mobile]\ndrive = \"car\"\nsize = [0.8, 0.5, 0.3]\n\
                   mass = 40.0\nwheel_radius = 0.08\ntrack = 0.45\nwheelbase = 0.5\n\
                   max_steer = 30.0\nmax_speed = 1.0\nmax_accel = 0.8\nmax_turn = 1.5\n\
                   lidar = { position = [0.0, 0.0, 0.4], rays = 360, min_range = 0.15, \
                   range = 12.0, noise = 0.0 }\n";

/// A car reaches a goal beside it, which it cannot turn to on the spot: its
/// heading changes only while it moves, and never faster than its tightest
/// turn allows.
#[test]
fn a_car_reaches_a_goal_beside_it_without_turning_on_the_spot() {
    let cfg = RobotConfig::parse(CAR).unwrap();
    let radius = match &cfg.kind {
        robo_msgs::RobotKind::Mobile(m) => m.min_turn_radius(),
        _ => unreachable!(),
    };
    assert!((radius - 0.5 / 30f64.to_radians().tan()).abs() < 1e-9);
    let mut run = Runner::new(&cfg, &scene("")).unwrap();
    for _ in 0..STEPS_PER_SECOND / 2 {
        run.step().unwrap();
    }
    let goal = [0.0, 3.0, 0.0];
    run.lead.brain.set_goal(Pose::at(goal));
    let end = run.sim.time() + 90.0;
    let mut backed = false;
    while run.sim.time() < end && run.lead.brain.state() != State::Reached {
        run.step().unwrap();
        let twist = run.sim.truth().twist;
        let speed = twist.linear[0].hypot(twist.linear[1]);
        let turn = twist.angular[2].abs();
        backed |= twist.linear[0] < -0.05;
        assert!(
            turn <= 1.5 * speed / radius + 0.1,
            "it turns at {turn} rad/s while it goes {speed} m/s"
        );
    }
    let at = run.sim.truth().pose.position;
    assert_eq!(run.lead.brain.state(), State::Reached, "ended at {at:?}");
    let off = (at[0] - goal[0]).hypot(at[1] - goal[1]);
    assert!(off < 0.45, "ended at {at:?}");
    assert!(backed, "it backed up to turn towards the goal");
}

/// Tracks slip sideways when they turn: told the same, a robot on tracks
/// turns more slowly than one on two wheels.
#[test]
fn tracks_turn_more_slowly_than_wheels() {
    let amr = robot_file("amr");
    let tracks = amr.replace("drive = \"differential\"", "drive = \"tracks\"");
    assert_ne!(tracks, amr);
    let mut turns = Vec::new();
    for text in [amr, tracks] {
        let cfg = RobotConfig::parse(&text).unwrap();
        let mut sim = Simulation::new(&cfg, &scene("")).unwrap();
        run_for(&mut sim, 0.5);
        let before = sim.truth().pose.yaw();
        drive(&mut sim, [0.0; 3], 0.8, 2.0);
        turns.push(turned(before, sim.truth().pose.yaw()));
    }
    let [wheels, tracks] = [turns[0], turns[1]];
    assert!(wheels > 1.2, "on wheels it turned {wheels} rad");
    assert!(
        tracks < 0.9 * wheels && tracks > 0.5 * wheels,
        "on tracks it turned {tracks} rad, on wheels {wheels} rad"
    );
}

/// A boat floats at the water's level, and drifts with the current while
/// nothing tells it to go.
#[test]
fn a_boat_floats_and_drifts_with_the_current() {
    let cfg = RobotConfig::parse(&robot_file("boat")).unwrap();
    let mut heights = Vec::new();
    for level in [0.4, 1.0] {
        let water = format!("[water]\nlevel = {level:.1}\ncurrent = [0.2, 0.0]\n");
        let mut sim = Simulation::new(&cfg, &scene(&water)).unwrap();
        run_for(&mut sim, 3.0);
        let start = sim.truth().pose.position;
        let mut low = f64::INFINITY;
        let mut high = f64::NEG_INFINITY;
        for _ in 0..12 {
            run_for(&mut sim, 1.0);
            let z = sim.truth().pose.position[2];
            (low, high) = (low.min(z), high.max(z));
        }
        assert!(
            high - low < 0.03,
            "at {level} m it bobs from {low} to {high}"
        );
        heights.push(high);
        let at = sim.truth().pose.position;
        assert!(
            at[0] - start[0] > 1.5,
            "it drifted from {start:?} to {at:?}"
        );
        assert!((at[1] - start[1]).abs() < 0.3, "{start:?} to {at:?}");
        let flowing = sim.truth().twist.linear;
        assert!(
            (flowing[0].hypot(flowing[1]) - 0.2).abs() < 0.05,
            "it drifts at {flowing:?}"
        );
    }
    // Deeper water holds it higher by as much.
    let rise = heights[1] - heights[0];
    assert!((rise - 0.6).abs() < 0.05, "it rose {rise} m");
}

/// Wind pushes a drone, which leans against it and stays near where it
/// hovers.
#[test]
fn a_drone_holds_its_place_in_the_wind() {
    let cfg = RobotConfig::parse(&robot_file("quadcopter")).unwrap();
    let wind = "[wind]\nspeed = 4.0\ndirection = 90.0\ngusts = 0.3\n";
    let mut sim = Simulation::new(&cfg, &scene(wind)).unwrap();
    drive(&mut sim, [0.0, 0.0, 0.6], 0.0, 2.5);
    // Without fresh commands, it hovers.
    run_for(&mut sim, 2.0);
    let hover = sim.truth().pose.position;
    assert!(hover[2] > 0.8, "it climbed to {hover:?}");
    let mut farthest: f64 = 0.0;
    for _ in 0..40 {
        run_for(&mut sim, 0.25);
        let at = sim.truth().pose.position;
        farthest = farthest.max((at[0] - hover[0]).hypot(at[1] - hover[1]));
    }
    assert!(farthest < 0.5, "the wind took it {farthest} m away");
}

/// The harbour has water and wind, and room for the boat where it starts
/// and at its places.
#[test]
fn the_harbour_has_room_for_the_boat() {
    let cfg = RobotConfig::parse(&robot_file("boat")).unwrap();
    let harbour = Scene::load(format!("{}/scenes/harbour.toml", root())).unwrap();
    assert!(harbour.water.is_some() && harbour.wind.is_some());
    Simulation::new(&cfg, &harbour).unwrap();
    let [x, y, _] = harbour.start;
    assert!(harbour.clearance([x, y]) > 0.7, "no room at the start");
    for place in &harbour.places {
        let room = harbour.clearance([place.at[0], place.at[1]]);
        assert!(room > 0.7, "no room at {}", place.name);
    }
    // They are written back as they were read.
    let again = Scene::parse(&toml::to_string(&harbour).unwrap()).unwrap();
    assert_eq!(again.water, harbour.water);
    assert_eq!(again.wind, harbour.wind);
}
