//! Labelled pictures, radar, gas sensors and microphones, and scenes that
//! change a little in every start.

use robo_msgs::RobotConfig;
use robo_sim::{STEPS_PER_SECOND, Scene, Simulation};

/// The AMR with a labelling camera, a radar, a gas sensor and a microphone.
fn rover() -> RobotConfig {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let amr = std::fs::read_to_string(format!("{root}/robots/amr.toml")).unwrap();
    let sensing = "\n[[type.mobile.camera]]\nname = \"eye\"\nposition = [0.3, 0.0, 0.3]\n\
                   range = 10.0\nlabels = true\n\
                   [[type.mobile.radar]]\nposition = [0.35, 0.0, 1.2]\nfov = 90.0\n\
                   resolution = 0.5\n\
                   [[type.mobile.gas_sensor]]\nkind = \"co2\"\nnoise = 0.0\n\
                   [[type.mobile.microphone]]\nnoise = 0.0\n";
    RobotConfig::parse(&(amr + sensing)).unwrap()
}

fn scene(more: &str) -> Scene {
    Scene::parse(&format!("name = \"Yard\"\nfloor = [20.0, 20.0]\n{more}")).unwrap()
}

fn run_for(sim: &mut Simulation, seconds: f64) {
    for _ in 0..(seconds * f64::from(STEPS_PER_SECOND)) as u32 {
        sim.step();
    }
}

#[test]
fn labels_tell_a_box_from_the_floor() {
    let cfg = rover();
    let ahead = "[[box]]\npos = [3.0, 0.0, 0.5]\nsize = [1.0, 1.0, 1.0]\nname = \"crate\"\n";
    let sim = Simulation::new(&cfg, &scene(ahead)).unwrap();
    let eye = cfg.cameras()[0].clone();
    assert!(eye.labels);
    let labels = sim.labels_of(0, &eye);
    let (w, h) = (labels.width, labels.height);
    assert_eq!(labels.ids.len(), w * h);
    let middle = labels.ids[h / 2 * w + w / 2];
    let bottom = labels.ids[(h - 1) * w + w / 2];
    assert!(middle != 0 && bottom != 0, "{middle} {bottom}");
    assert_ne!(middle, bottom);
    let thing = |id: u32| labels.things.iter().find(|t| t.id == id).unwrap();
    assert_eq!(thing(middle).kind, "box");
    assert_eq!(thing(middle).name, "crate");
    assert_eq!(thing(bottom).kind, "floor");
    assert!(thing(middle).pixels > 10);
    // The same numbers in the next picture, and in colour, other colours.
    assert_eq!(sim.labels_of(0, &eye).ids, labels.ids);
    let rgba = labels.rgba();
    let colour = |i: usize| &rgba[4 * i..4 * i + 3];
    assert_ne!(colour(h / 2 * w + w / 2), colour((h - 1) * w + w / 2));
}

#[test]
fn radar_sees_a_person_coming_nearer() {
    let cfg = rover();
    let person = "[[cylinder]]\npos = [8.0, 0.0, 0.9]\nradius = 0.3\nheight = 1.8\n\
                  person = true\nwalk_to = [2.0, 0.0]\nspeed = 1.0\n";
    let mut sim = Simulation::new(&cfg, &scene(person)).unwrap();
    run_for(&mut sim, 1.0);
    let radar = cfg.radars()[0].clone();
    let echoes = sim.radar_of(0, &radar);
    let found = echoes
        .iter()
        .find(|e| e.bearing.abs() < 10.0 && (4.0..8.0).contains(&e.range));
    let Some(echo) = found else {
        panic!("no echo of the person: {echoes:?}");
    };
    assert!((echo.closing - 1.0).abs() < 0.3, "{echo:?}");
}

#[test]
fn a_gas_sensor_near_the_source_reads_more() {
    let cfg = rover();
    let leak = "[wind]\nspeed = 1.0\ndirection = 0.0\n\
                [[gas]]\nat = [5.0, 0.0, 0.3]\nrate = 10.0\nkind = \"co2\"\n";
    let mut sim = Simulation::new(&cfg, &scene(leak)).unwrap();
    // Downwind of the leak, and as far upwind of it.
    let near = sim.add_robot(&cfg, [6.0, 0.0, 0.0]).unwrap();
    let upwind = sim.add_robot(&cfg, [4.0, 0.0, 0.0]).unwrap();
    let sensor = cfg.gas_sensors()[0].clone();
    let far = sim.gas_of(0, &sensor).unwrap();
    let close = sim.gas_of(near, &sensor).unwrap();
    assert!(close > far, "{close} near, {far} far");
    assert!(close > sim.gas_of(upwind, &sensor).unwrap());
    // Another gas is not there.
    let methane = robo_msgs::GasSensor {
        kind: "methane".into(),
        ..sensor
    };
    assert_eq!(sim.gas_of(near, &methane), Some(0.0));
}

#[test]
fn a_microphone_hears_where_the_alarm_is() {
    let cfg = rover();
    let alarm = "[[sound]]\nat = [0.0, 5.0, 1.0]\nloudness = 85.0\nkind = \"alarm\"\n";
    let sim = Simulation::new(&cfg, &scene(alarm)).unwrap();
    let heard = sim.hear_of(0, &cfg.microphones()[0]).unwrap();
    assert_eq!(heard.kind.as_deref(), Some("alarm"));
    let bearing = heard.bearing.unwrap();
    assert!((bearing - 90.0).abs() < 5.0, "{bearing}");
    assert!(heard.loudness > 60.0 && heard.loudness < 85.0, "{heard:?}");
}

#[test]
fn randomize_gives_the_same_scene_for_the_same_seed() {
    let loose = "[[box]]\npos = [2.0, 0.0, 0.25]\nsize = [0.5, 0.5, 0.5]\nmass = 5.0\n\
                 [[box]]\npos = [0.0, 3.0, 1.0]\nsize = [4.0, 0.2, 2.0]\n\
                 [randomize]\npositions = 0.5\ncolours = true\nlight = 0.5\nseed = 7\n";
    let s = scene(loose);
    assert_eq!(s.randomized(7), s.randomized(7));
    assert_ne!(s.randomized(7), s.randomized(8));
    let moved = s.randomized(8);
    let [x, y, _] = moved.boxes[0].pos;
    assert!((x - 2.0).abs() <= 0.5 && y.abs() <= 0.5, "{x} {y}");
    // A fixed wall stays where it is.
    assert_eq!(moved.boxes[1].pos, s.boxes[1].pos);
    // A simulation of it starts.
    Simulation::new(&rover(), &s).unwrap();
}

/// The 3D view draws the scene as the simulation changed it, not as its
/// file has it, and finds where its gases and sounds are, to show them.
#[test]
fn the_view_draws_the_randomized_scene() {
    let more = "[[box]]\npos = [2.0, 0.0, 0.25]\nsize = [0.5, 0.5, 0.5]\nmass = 5.0\n\
                color = [0.5, 0.5, 0.5]\n\
                [[gas]]\nat = [1.0, 1.0, 0.5]\n[[sound]]\nat = [-1.0, 1.0, 1.0]\n\
                [randomize]\ncolours = true\nseed = 3\n";
    let s = scene(more);
    let varied = s.randomized(3).boxes[0].color.unwrap();
    assert_ne!(varied, [0.5, 0.5, 0.5]);
    let sim = Simulation::new(&rover(), &s).unwrap();
    assert!(sim.visuals().iter().any(|v| v.color == varied));
    assert_eq!(sim.gas_sources()[0].at, [1.0, 1.0, 0.5]);
    assert_eq!(sim.sound_sources()[0].at, [-1.0, 1.0, 1.0]);
}

/// The AMR with an ultrasonic sensor ahead that measures from 0.5 m.
fn sonar() -> RobotConfig {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let amr = std::fs::read_to_string(format!("{root}/robots/amr.toml")).unwrap();
    let sonar = "\n[[type.mobile.ranges]]\nkind = \"ultrasonic\"\n\
                 position = [0.3, 0.0, 0.1]\nmin_range = 0.5\nrange = 4.0\n";
    RobotConfig::parse(&(amr + sonar)).unwrap()
}

/// What the first range sensor measures with a wall `ahead` metres in front
/// of the robot's middle.
fn sonar_reads(ahead: f32) -> robo_msgs::Range {
    let x = ahead + 0.1;
    let wall = format!("[[box]]\npos = [{x}, 0.0, 0.5]\nsize = [0.2, 2.0, 1.0]\n");
    let mut sim = Simulation::new(&sonar(), &scene(&wall)).unwrap();
    for _ in 0..3 * STEPS_PER_SECOND {
        let ranges = sim.step().map(|s| s.ranges).unwrap_or_default();
        if let Some(r) = ranges.into_iter().next() {
            return r;
        }
    }
    panic!("no range reading");
}

/// Something nearer than a range sensor's minimum reads as that minimum:
/// too close, which is in the way, not "nothing there".
#[test]
fn a_range_sensor_reads_its_minimum_when_something_is_too_close() {
    let close = sonar_reads(0.55);
    assert_eq!(close.range, close.min_range);
    assert_eq!(close.min_range, 0.5);
    // Farther, it measures: the sensor sits 0.3 m ahead of the middle.
    let far = sonar_reads(2.0);
    assert!((far.range - 1.7).abs() < 0.2, "{}", far.range);
}

/// `[randomize]` light makes everything that cameras see brighter or
/// darker, the floor too, and the seed of the start is kept.
#[test]
fn randomized_light_dims_the_whole_picture() {
    let cfg = rover();
    let eye = cfg.cameras()[0].clone();
    let plain = Simulation::new(&cfg, &scene("")).unwrap();
    assert_eq!(plain.randomize_seed(), None);
    assert_eq!(plain.randomized_light(), 1.0);
    let probe = scene("[randomize]\nlight = 1.0\n");
    let seed = (0..100)
        .find(|&k| (probe.brightness_for(k) - 1.0).abs() > 0.3)
        .unwrap();
    let text = format!("[randomize]\nlight = 1.0\nseed = {seed}\n");
    let lit = Simulation::new(&cfg, &scene(&text)).unwrap();
    assert_eq!(lit.randomize_seed(), Some(seed));
    let bright = lit.randomized_light();
    assert_eq!(bright, probe.brightness_for(seed));
    let sum = |sim: &Simulation| -> u64 {
        let rgba = sim.look_of(0, &eye).rgba;
        rgba.iter().map(|&c| u64::from(c)).sum()
    };
    let (before, after) = (sum(&plain), sum(&lit));
    assert_eq!(after < before, bright < 1.0, "{before} {after} at {bright}");
    assert_ne!(after, before);
    // Without a seed, one is made and kept.
    let unseeded = Simulation::new(&cfg, &probe).unwrap();
    assert!(unseeded.randomize_seed().is_some());
}

/// A recorded run's people are put where they were then, for its pictures.
#[test]
fn people_are_put_where_a_run_had_them() {
    let person = "[[cylinder]]\npos = [3.0, 3.0, 0.9]\nradius = 0.25\nheight = 1.8\n\
                  person = true\nwalk_to = [3.0, 8.0]\nspeed = 1.0\n";
    let (cfg, s) = (rover(), scene(person));
    let mut walking = Simulation::new(&cfg, &s).unwrap();
    run_for(&mut walking, 1.0);
    let walked = walking.walked();
    assert!(walked.len() == 1 && walked[0][0] > 0.5, "{walked:?}");
    let mut again = Simulation::new(&cfg, &s).unwrap();
    again.put_walkers(&walked);
    // The person's parts come first of what moves.
    let k = walking.moving_visuals()[0];
    let (now, then) = (again.pose_of_visual(k).0, walking.pose_of_visual(k).0);
    let off = (now[0] - then[0]).hypot(now[1] - then[1]);
    assert!(off < 0.05, "{now:?} {then:?}");
}
