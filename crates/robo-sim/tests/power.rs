//! Wheel encoders, a battery that runs down and charges on a dock, and an
//! event camera that sees what changes.

use robo_msgs::{Command, RobotConfig, Twist};
use robo_sim::scene::ThingKind;
use robo_sim::{BATTERY_EMPTY, EventMemory, STEPS_PER_SECOND, Scene, Simulation};

/// The AMR with wheel encoders, a battery and an event camera.
fn rover(battery: &str) -> RobotConfig {
    rover_with(battery, 0.0)
}

/// The same, with encoders off by `noise` of the distance.
fn rover_with(battery: &str, noise: f64) -> RobotConfig {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let amr = std::fs::read_to_string(format!("{root}/robots/amr.toml")).unwrap();
    let amr = amr.replace("\r\n", "\n");
    let more = format!(
        "\n[type.mobile.encoders]\nticks_per_rev = 1000\nnoise = {noise:?}\n\
         \n[type.mobile.battery]\n{battery}\
         \n[[type.mobile.event_camera]]\nposition = [0.3, 0.0, 0.3]\nsize = [120, 90]\n"
    );
    RobotConfig::parse(&(amr + &more)).unwrap()
}

fn scene(more: &str) -> Scene {
    Scene::parse(&format!("name = \"Yard\"\nfloor = [20.0, 20.0]\n{more}")).unwrap()
}

/// Drives the first robot at `speed` m/s, turning at `turn` rad/s.
fn drive(sim: &mut Simulation, speed: f64, turn: f64, seconds: f64) {
    let cmd = Command::Velocity(Twist {
        linear: [speed, 0.0, 0.0],
        angular: [0.0, 0.0, turn],
    });
    for _ in 0..(seconds * f64::from(STEPS_PER_SECOND)) as u32 {
        sim.command(&cmd).unwrap();
        sim.step();
    }
}

#[test]
fn encoders_count_how_far_the_wheels_rolled() {
    let cfg = rover("");
    let mut sim = Simulation::new(&cfg, &scene("")).unwrap();
    let still = sim.encoders_of(0).unwrap();
    assert_eq!(still.ticks, [0, 0]);
    assert_eq!(still.ticks_per_rev, 1000);
    let from = sim.pose_of(0).position;
    drive(&mut sim, 0.5, 0.0, 3.0);
    let to = sim.pose_of(0).position;
    let went = (to[0] - from[0]).hypot(to[1] - from[1]);
    let wheels = sim.encoders_of(0).unwrap();
    // A turn of a wheel of 9 cm is 0.565 m: 1000 ticks.
    let rolled = went / (std::f64::consts::TAU * 0.09) * 1000.0;
    for ticks in wheels.ticks {
        let off = (ticks as f64 - rolled).abs() / rolled;
        assert!(off < 0.1, "{ticks} ticks for {rolled:.0}");
    }
    assert!(
        wheels.speed.iter().all(|s| (s - 0.5).abs() < 0.1),
        "{wheels:?}"
    );
    // Turning on the spot, the sides roll opposite ways.
    let before = wheels.ticks;
    drive(&mut sim, 0.0, 1.0, 1.0);
    let after = sim.encoders_of(0).unwrap().ticks;
    assert!(
        after[0] < before[0] && after[1] > before[1],
        "{before:?} {after:?}"
    );
    // A robot without them has none.
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let plain = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
    let plain = Simulation::new(&plain, &scene("")).unwrap();
    assert!(plain.encoders_of(0).is_none() && plain.battery_of(0).is_none());
}

#[test]
fn encoder_noise_is_one_error_per_wheel_for_the_run() {
    let mut clean = Simulation::new(&rover(""), &scene("")).unwrap();
    let mut noisy = Simulation::new(&rover_with("", 0.05), &scene("")).unwrap();
    // The noise does not move the robot, so both runs drive the same.
    drive(&mut clean, 0.5, 0.0, 2.0);
    drive(&mut noisy, 0.5, 0.0, 2.0);
    let a = clean.encoders_of(0).unwrap().ticks;
    let b = noisy.encoders_of(0).unwrap().ticks;
    let off = [0, 1].map(|k| b[k] as f64 / a[k] as f64 - 1.0);
    // Each wheel is off by its own share, which stays as it drives on: an
    // error drawn afresh each step would average out to nearly nothing.
    assert!(off.iter().any(|s| s.abs() > 0.002), "{off:?}");
    assert!(off.iter().all(|s| s.abs() < 0.3), "{off:?}");
}

#[test]
fn an_empty_battery_stops_the_robot() {
    // 0.01 Wh at 10 W: empty after 3.6 seconds standing still.
    let cfg = rover("capacity = 0.01\nidle = 10.0\n");
    let mut sim = Simulation::new(&cfg, &scene("")).unwrap();
    let full = sim.battery_of(0).unwrap();
    assert_eq!(full.percent, 100.0);
    assert!(!full.empty && !full.charging && full.dock.is_none());
    assert!((full.volts - 25.2).abs() < 1e-9);
    drive(&mut sim, 0.0, 0.0, 1.0);
    let lower = sim.battery_of(0).unwrap();
    assert!(lower.percent < 80.0 && lower.percent > 60.0, "{lower:?}");
    assert!((lower.watts - 10.0).abs() < 0.5, "{lower:?}");
    assert!(sim.thing_holds("battery above 50").unwrap());
    drive(&mut sim, 0.0, 0.0, 3.0);
    let empty = sim.battery_of(0).unwrap();
    assert!(empty.empty && empty.percent == 0.0, "{empty:?}");
    assert!(sim.thing_holds("battery empty").unwrap());
    assert!(!BATTERY_EMPTY.is_empty());
    // Told to drive, it stays where it is.
    let from = sim.pose_of(0).position;
    drive(&mut sim, 0.8, 0.0, 2.0);
    let to = sim.pose_of(0).position;
    assert!(
        (to[0] - from[0]).hypot(to[1] - from[1]) < 0.05,
        "{from:?} {to:?}"
    );
    // A new battery, and it drives again.
    sim.set_battery_of(0, 100.0);
    drive(&mut sim, 0.8, 0.0, 1.0);
    assert!(sim.pose_of(0).position[0] - to[0] > 0.2);
    // Words that make no sense are wrong.
    assert!(sim.thing_holds("battery above lots").is_err());
}

#[test]
fn a_dock_charges_the_robot_that_stands_on_it() {
    let cfg = rover("capacity = 10.0\nstart = 50.0\n");
    let dock = "[[dock]]\nname = \"base\"\nat = [0.0, 0.0]\npower = 200.0\n";
    let mut sim = Simulation::new(&cfg, &scene(dock)).unwrap();
    drive(&mut sim, 0.0, 0.0, 2.0);
    let b = sim.battery_of(0).unwrap();
    assert!(b.charging && b.percent > 50.0, "{b:?}");
    assert_eq!(b.dock.as_deref(), Some("base"));
    assert!(b.watts < 0.0);
    let reading = sim.thing_reading(ThingKind::Dock, "base").unwrap();
    assert!(reading.on && reading.value > 199.0, "{reading:?}");
    assert!(sim.thing_holds("dock base charging").unwrap());
    assert!(sim.thing_holds("battery charging").unwrap());
    // Off the dock, it runs down again, and the dock is free.
    drive(&mut sim, -0.6, 0.0, 3.0);
    let b = sim.battery_of(0).unwrap();
    assert!(!b.charging && b.dock.is_none() && b.watts > 0.0, "{b:?}");
    assert!(sim.thing_holds("dock base free").unwrap());
    // The scene editor places, turns and copies docks as other things.
    let mut s = scene(dock);
    let k = s.copy_thing(ThingKind::Dock, 0).unwrap();
    s.turn_thing(ThingKind::Dock, k, 90.0);
    assert_eq!(s.docks[k].yaw, 90.0);
    assert_ne!(s.docks[k].name, "base");
    assert_eq!(s.thing_names(ThingKind::Dock).len(), 2);
    assert!(s.thing_box(ThingKind::Dock, k).is_some());
}

#[test]
fn an_event_camera_sees_only_what_changes() {
    let cfg = rover("");
    let crate_ahead = "[[box]]\npos = [3.0, 0.0, 0.5]\nsize = [1.0, 1.0, 1.0]\n\
                       color = [0.05, 0.05, 0.05]\n";
    let mut sim = Simulation::new(&cfg, &scene(crate_ahead)).unwrap();
    let camera = cfg.event_cameras()[0].clone();
    let mut memory = EventMemory::default();
    // The first look only remembers.
    let first = sim.events_of(0, &camera, &mut memory);
    assert_eq!((first.width, first.height), (120, 90));
    assert_eq!(first.count(), 0);
    // Standing still, nothing changes.
    drive(&mut sim, 0.0, 0.0, 0.2);
    assert_eq!(sim.events_of(0, &camera, &mut memory).count(), 0);
    // Turning, the crate's edges move.
    drive(&mut sim, 0.0, 1.0, 0.3);
    let turned = sim.events_of(0, &camera, &mut memory);
    assert!(turned.count() > 20, "{} events", turned.count());
    assert!((turned.seconds - 0.3).abs() < 0.01, "{}", turned.seconds);
    let rgba = turned.rgba();
    assert_eq!(rgba.len(), 120 * 90 * 4);
    assert!(rgba.as_chunks::<4>().0.iter().any(|p| p[0] != 128));
    // After a restart, facing the crate again, the first look only
    // remembers: it does not compare with the turned view.
    let again = Simulation::new(&cfg, &scene(crate_ahead)).unwrap();
    assert_eq!(again.events_of(0, &camera, &mut memory).count(), 0);
    // A large sensor is seen coarser, in its proportions.
    let big = robo_msgs::EventCamera {
        size: [1280, 720],
        ..camera
    };
    let seen = sim.events_of(0, &big, &mut EventMemory::default());
    assert!(
        seen.width * seen.height <= 346 * 260,
        "{}x{}",
        seen.width,
        seen.height
    );
    assert!(seen.width > seen.height);
}
