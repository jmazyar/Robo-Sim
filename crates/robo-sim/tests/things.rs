//! Doors, valves, gauges, buttons, lifts and conveyors of a scene: a robot
//! that drives into a door pushes it open, a valve that is turned moves the
//! gauge that shows it, and a button calls a lift.

use robo_msgs::{Command, RobotConfig, Twist};
use robo_sim::scene::ThingKind;
use robo_sim::{STEPS_PER_SECOND, Scene, Simulation};
use std::f64::consts::FRAC_PI_4;

const ROOT: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");

fn amr() -> RobotConfig {
    RobotConfig::load(format!("{ROOT}/robots/amr.toml")).unwrap()
}

/// An empty floor with these things, and the robot at the middle.
fn scene(things: &str) -> Scene {
    let head = "name = \"Plant\"\nfloor = [20.0, 20.0]\nstart = [0.0, 0.0, 0.0]\n";
    Scene::parse(&format!("{head}{things}")).unwrap()
}

fn run_for(sim: &mut Simulation, seconds: f64) {
    for _ in 0..(seconds * f64::from(STEPS_PER_SECOND)) as u32 {
        sim.step();
    }
}

/// Drives the robot straight ahead at this speed for some seconds.
fn drive(sim: &mut Simulation, speed: f64, seconds: f64) {
    let ahead = Command::Velocity(Twist {
        linear: [speed, 0.0, 0.0],
        ..Twist::default()
    });
    for _ in 0..(seconds * f64::from(STEPS_PER_SECOND)) as u32 {
        sim.command(&ahead).unwrap();
        sim.step();
    }
}

/// Uses a thing as a program does. Returns whether it could.
fn act(sim: &mut Simulation, kind: ThingKind, name: &str, act: &str, value: Option<f64>) -> bool {
    sim.use_thing(kind, name, act, value).is_ok()
}

fn value(sim: &Simulation, kind: ThingKind, name: &str) -> f64 {
    sim.thing_reading(kind, name).unwrap().value
}

#[test]
fn a_robot_that_drives_into_a_door_pushes_it_open() {
    // Its hinge is on the right, and it opens away from the robot.
    let door = "[[door]]\nname = \"main\"\nat = [1.5, -0.45]\nyaw = 90.0\nswing = -90.0\n";
    let mut sim = Simulation::new(&amr(), &scene(door)).unwrap();
    run_for(&mut sim, 0.5);
    assert!(sim.thing_holds("door main closed").unwrap());
    drive(&mut sim, 0.4, 7.0);
    let angle = value(&sim, ThingKind::Door, "main");
    assert!(angle < -0.5, "the door turned by only {angle} rad");
    // No further than it swings.
    assert!(angle > -1.7, "the door turned by {angle} rad");
    assert!(sim.thing_holds("door main open").unwrap());
    assert!(sim.truth().pose.position[0] > 1.6, "the robot went through");
}

#[test]
fn a_latched_door_opens_only_when_told() {
    let door = "[[door]]\nname = \"main\"\nat = [1.5, -0.45]\nyaw = 90.0\nswing = -90.0\n\
                latched = true\n";
    let mut sim = Simulation::new(&amr(), &scene(door)).unwrap();
    drive(&mut sim, 0.4, 4.0);
    let angle = value(&sim, ThingKind::Door, "main");
    assert!(angle.abs() < 0.05, "the latched door turned by {angle} rad");
    assert!(act(&mut sim, ThingKind::Door, "main", "open", None));
    run_for(&mut sim, 5.0);
    assert!(sim.thing_holds("door main at -90°").unwrap());
    assert!(!act(&mut sim, ThingKind::Door, "main", "lock", None));
}

#[test]
fn turning_a_valve_moves_the_gauge_that_shows_it() {
    let plant = "[[valve]]\nname = \"v1\"\nat = [3.0, 2.0, 1.0]\nturns = 0.25\n\
                 [[gauge]]\nname = \"pressure\"\nat = [3.0, 2.6, 1.4]\nmax = 10.0\n\
                 unit = \"bar\"\nfollows = \"v1\"\n";
    let mut sim = Simulation::new(&amr(), &scene(plant)).unwrap();
    run_for(&mut sim, 0.2);
    assert!(value(&sim, ThingKind::Gauge, "pressure").abs() < 0.01);
    // Half way: a quarter turn opens it all the way.
    assert!(act(
        &mut sim,
        ThingKind::Valve,
        "v1",
        "turn",
        Some(FRAC_PI_4)
    ));
    run_for(&mut sim, 3.0);
    assert!(sim.thing_holds("valve v1 at 45°").unwrap());
    let shown = value(&sim, ThingKind::Gauge, "pressure");
    assert!((shown - 5.0).abs() < 0.3, "the gauge shows {shown} bar");
    assert!(act(&mut sim, ThingKind::Valve, "v1", "open", None));
    run_for(&mut sim, 3.0);
    assert!(sim.thing_holds("gauge pressure at 10").unwrap());
    assert!(sim.thing_holds("valve v1 open").unwrap());
    // A program cannot set a gauge that shows a valve.
    assert!(!act(
        &mut sim,
        ThingKind::Gauge,
        "pressure",
        "set",
        Some(3.0)
    ));
}

#[test]
fn a_button_calls_the_lift_to_its_next_stop() {
    let goods = "[[lift]]\nname = \"goods\"\nat = [4.0, 3.0]\nstops = [0.0, 1.0]\nspeed = 0.5\n\
                 [[button]]\nname = \"call\"\nat = [4.0, 1.0, 1.0]\nlift = \"goods\"\n";
    let mut sim = Simulation::new(&amr(), &scene(goods)).unwrap();
    run_for(&mut sim, 0.2);
    assert!(sim.thing_holds("lift goods at 0 m").unwrap());
    assert!(act(&mut sim, ThingKind::Button, "call", "press", None));
    run_for(&mut sim, 1.0);
    assert!(sim.thing_holds("lift goods moving").unwrap());
    run_for(&mut sim, 2.0);
    assert!(sim.thing_holds("lift goods at 1 m").unwrap());
    assert!(sim.thing_holds("lift goods still").unwrap());
    assert_eq!(
        value(&sim, ThingKind::Button, "call") as u32,
        1,
        "pressed once"
    );
    // Called again, it goes back down.
    assert!(act(&mut sim, ThingKind::Button, "call", "press", None));
    run_for(&mut sim, 3.0);
    assert!(sim.thing_holds("lift goods at 0 m").unwrap());
    // A program sends it anywhere between its stops.
    assert!(act(&mut sim, ThingKind::Lift, "goods", "go", Some(0.4)));
    run_for(&mut sim, 2.0);
    assert!((value(&sim, ThingKind::Lift, "goods") - 0.4).abs() < 0.01);
}

#[test]
fn a_robot_presses_a_button_by_driving_into_it() {
    // Low, facing the robot.
    let goods = "[[lift]]\nname = \"goods\"\nat = [4.0, 3.0]\nstops = [0.0, 1.0]\n\
                 [[button]]\nname = \"call\"\nat = [1.2, 0.0, 0.2]\nyaw = 180.0\n\
                 lift = \"goods\"\n";
    let mut sim = Simulation::new(&amr(), &scene(goods)).unwrap();
    drive(&mut sim, 0.3, 4.0);
    assert!(
        value(&sim, ThingKind::Button, "call") >= 1.0,
        "it was not pressed"
    );
    assert!(
        value(&sim, ThingKind::Lift, "goods") > 0.05,
        "the lift did not go"
    );
}

#[test]
fn a_robot_in_the_dock_starts_the_conveyor_which_carries_a_crate() {
    let line = "[[conveyor]]\nname = \"line\"\nat = [0.0, 4.0]\nsize = [4.0, 0.6, 0.8]\n\
                speed = 0.3\nrunning = false\n\
                [[box]]\npos = [-1.0, 4.0, 0.95]\nsize = [0.3, 0.3, 0.3]\nmass = 2.0\n\
                [[trigger]]\nname = \"dock\"\nat = [1.5, 0.0]\nsize = [1.0, 1.0]\n\
                starts = \"line\"\n";
    let mut sim = Simulation::new(&amr(), &scene(line)).unwrap();
    run_for(&mut sim, 1.0);
    assert!(sim.thing_holds("conveyor line stopped").unwrap());
    // The crate is the only shape of the scene that moves.
    let crate_at = |sim: &Simulation| sim.poses()[sim.moving_visuals()[0]].0[0];
    let before = crate_at(&sim);
    drive(&mut sim, 0.5, 3.0);
    assert!(sim.thing_holds("trigger dock occupied").unwrap());
    assert!(sim.thing_holds("conveyor line running").unwrap());
    run_for(&mut sim, 3.0);
    let moved = crate_at(&sim) - before;
    assert!(moved > 0.5, "the crate moved by {moved} m");
}

#[test]
fn the_inspection_scene_has_its_things_and_room_to_drive() {
    let scene = Scene::load(format!("{ROOT}/scenes/inspection.toml")).unwrap();
    let sim = Simulation::new(&amr(), &scene).unwrap();
    let readings = sim.thing_readings();
    let kinds: Vec<ThingKind> = readings.iter().map(|r| r.kind).collect();
    for kind in [
        ThingKind::Door,
        ThingKind::Valve,
        ThingKind::Gauge,
        ThingKind::Button,
        ThingKind::Conveyor,
        ThingKind::Lift,
        ThingKind::Trigger,
    ] {
        assert!(kinds.contains(&kind), "no {}", kind.name());
    }
    assert!(sim.thing_holds("door main closed").unwrap());
    let [x, y, _] = scene.start;
    assert!(scene.clearance([x, y]) > 0.4, "no room at the start");
    for place in &scene.places {
        let room = scene.clearance([place.at[0], place.at[1]]);
        assert!(room > 0.4, "no room at {}", place.name);
    }
}
