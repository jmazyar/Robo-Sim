//! What a robot has besides its sensors and motors: a pan-tilt head turns
//! what sits on it, satellite positioning and a compass tell where the robot
//! is on the Earth, and touch sensors feel the floor.

use robo_msgs::RobotConfig;
use robo_sim::{STEPS_PER_SECOND, Scene, Simulation};

/// The AMR with a pan-tilt head, a camera on it, a light, satellite
/// positioning, a compass and a barometer.
fn rover() -> RobotConfig {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let amr = std::fs::read_to_string(format!("{root}/robots/amr.toml")).unwrap();
    let devices = "\n[[type.mobile.pan_tilt]]\nname = \"head\"\nposition = [0.0, 0.0, 0.5]\n\
                   pan = [-90.0, 90.0]\ntilt = [-30.0, 60.0]\nspeed = 90.0\n\
                   [[type.mobile.camera]]\nname = \"eye\"\nposition = [0.05, 0.0, 0.0]\n\
                   fov = 60.0\nrange = 10.0\non = \"head\"\n\
                   [[type.mobile.light]]\nname = \"front\"\nposition = [0.3, 0.0, 0.2]\n\
                   [type.mobile.gps]\nnoise = 0.5\n\
                   [type.mobile.compass]\n\
                   [type.mobile.barometer]\n";
    RobotConfig::parse(&(amr + devices)).unwrap()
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
fn a_pan_tilt_head_turns_to_its_goal_within_its_range() {
    let mut sim = Simulation::new(&rover(), &scene("")).unwrap();
    let head = &sim.heads_of(0)[0];
    assert_eq!([head.pan, head.tilt], [0.0, 0.0]);
    // Too far to the left and up: it goes as far as it can.
    let goal = sim.aim_head_of(0, "head", 120.0, -50.0).unwrap();
    assert_eq!(goal, [90.0, -30.0]);
    // At 90° a second, it is half way after half a second.
    run_for(&mut sim, 0.5);
    let pan = sim.heads_of(0)[0].pan;
    assert!((pan - 45.0).abs() < 2.0, "it panned to {pan}");
    run_for(&mut sim, 1.0);
    let head = &sim.heads_of(0)[0];
    assert_eq!([head.pan, head.tilt], [90.0, -30.0]);
    // An empty name means the first head; another is not there.
    assert!(sim.aim_head_of(0, "", -10.0, 10.0).is_ok());
    assert!(sim.aim_head_of(0, "neck", 0.0, 0.0).is_err());
}

#[test]
fn a_camera_on_a_head_turns_with_it() {
    let cfg = rover();
    let crate_on_the_left = "[[box]]\npos = [0.0, 3.0, 0.5]\nsize = [0.6, 0.6, 1.0]\n\
                             name = \"crate\"\n";
    let mut sim = Simulation::new(&cfg, &scene(crate_on_the_left)).unwrap();
    let eye = cfg.cameras()[0].clone();
    assert_eq!(eye.name, "eye");
    run_for(&mut sim, 0.2);
    assert!(!sim.sees(&eye, "crate"), "it looks ahead, not to the left");
    sim.aim_head_of(0, "head", 90.0, 0.0).unwrap();
    run_for(&mut sim, 1.5);
    assert!(sim.sees(&eye, "crate"), "it turned to the left");
    // Looking at a point turns the head so that the camera looks there.
    sim.aim_head_of(0, "head", 0.0, 0.0).unwrap();
    run_for(&mut sim, 1.5);
    let [pan, tilt] = sim.look_at_of(0, "eye", [0.0, 3.0, 0.5]).unwrap();
    assert!((pan - 90.0).abs() < 3.0, "pan {pan}");
    assert!(tilt.abs() < 5.0, "tilt {tilt}");
    run_for(&mut sim, 1.5);
    assert!(sim.sees(&eye, "crate"));
}

#[test]
fn positioning_finds_the_robot_near_the_scene_origin() {
    let cfg = rover();
    // Without [geo], where the equator meets the prime meridian.
    let mut sim = Simulation::new(&cfg, &scene("")).unwrap();
    run_for(&mut sim, 0.5);
    let [lat, lon, height] = sim.gps_of(0).unwrap();
    // 0.0001° is about 11 m.
    assert!(lat.abs() < 1e-4 && lon.abs() < 1e-4, "{lat}, {lon}");
    assert!(height.abs() < 5.0, "{height}");
    // It faces along x, which is east when north is along y.
    let heading = sim.compass_of(0).unwrap();
    assert!((heading - 90.0).abs() < 10.0, "{heading}");
    let up = sim.barometer_of(0).unwrap();
    assert!(up.abs() < 2.0, "{up}");
    // A scene somewhere else.
    let there = scene("[geo]\nlat = 52.5\nlon = 13.4\nheight = 34.0\n");
    let mut sim = Simulation::new(&cfg, &there).unwrap();
    run_for(&mut sim, 0.5);
    let [lat, lon, height] = sim.gps_of(0).unwrap();
    assert!((lat - 52.5).abs() < 1e-4 && (lon - 13.4).abs() < 1e-4);
    assert!((height - 34.0).abs() < 5.0, "{height}");
    // Lights are drawn by the app; the simulation keeps how they are.
    assert_eq!(sim.lights_of(0).len(), 1);
    let before = sim.lights_changed();
    sim.switch_light_of(0, "front", true).unwrap();
    assert!(sim.lights_of(0)[0].on);
    assert!(sim.lights_changed() > before);
    assert!(sim.switch_light_of(0, "back", true).is_err());
    assert!(sim.light_place_of(0, 0).is_some());
}

/// A dog whose 3D model has a head and a foot: a touch sensor on the foot
/// feels the floor, one on the head feels nothing, and a camera sits on the
/// head.
#[test]
fn a_touch_sensor_on_a_foot_feels_the_floor() {
    let urdf = "<robot name=\"dog\"><link name=\"body\"/><link name=\"head\"/>\
                <link name=\"foot\"/>\
                <joint name=\"neck\" type=\"fixed\"><parent link=\"body\"/>\
                <child link=\"head\"/><origin xyz=\"0.3 0 0.1\"/></joint>\
                <joint name=\"leg\" type=\"fixed\"><parent link=\"body\"/>\
                <child link=\"foot\"/><origin xyz=\"0.2 0.1 -0.3\"/></joint></robot>";
    let file = std::env::temp_dir().join(format!("robo-sim-dog-{}.urdf", std::process::id()));
    std::fs::write(&file, urdf).unwrap();
    let text = format!(
        "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.31, 0.4]\nmass = 15.0\n\
         max_speed = 1.5\nmax_accel = 1.0\nmax_turn = 1.5\n\
         [type.legged.skin]\nmodel = '{}'\norigin = [0.0, 0.0, 0.3]\n\
         [[type.legged.touch]]\nname = \"foot\"\non = \"foot\"\nradius = 0.05\n\
         [[type.legged.touch]]\nname = \"head\"\non = \"head\"\nradius = 0.05\n\
         [[type.legged.camera]]\nname = \"face\"\nposition = [0.05, 0.0, 0.0]\non = \"head\"\n",
        file.display()
    );
    let cfg = RobotConfig::parse(&text).unwrap();
    let mut sim = Simulation::new(&cfg, &scene("")).unwrap();
    std::fs::remove_file(&file).unwrap();
    run_for(&mut sim, 0.5);
    assert_eq!(sim.touching_of(0, "foot"), Some(true));
    assert_eq!(sim.touching_of(0, "head"), Some(false));
    assert_eq!(sim.touching_of(0, "tail"), None);
    let all = sim.touches_of(0);
    assert_eq!(all.len(), 2);
    assert!(sim.model_links_of(0).contains(&"head"));
    // Something on a link that is not there is refused.
    let wrong = text.replace("on = \"head\"\n", "on = \"nose\"\n");
    std::fs::write(&file, urdf).unwrap();
    let refused = Simulation::new(&RobotConfig::parse(&wrong).unwrap(), &scene(""));
    std::fs::remove_file(&file).unwrap();
    let why = refused.err().expect("nothing called nose").to_string();
    assert!(why.contains("nose"), "{why}");
}
