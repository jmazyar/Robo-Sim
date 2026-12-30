//! What a real robot has besides its body and its first arm: lights, and
//! more arms, each on topics of its own.

use robo_link::{Address, Driver, Practice, Report, RobotLink, Terms, ToRobot};
use robo_msgs::{
    ArmTopics, Bool, Command, Light, LightKind, RobotConfig, RobotKind, Step, Wire, Words, decode,
};
use robo_sim::Scene;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use zenoh::Wait;

/// A light that its table does not let the app switch is switched only in
/// the simulation: nothing goes to the robot. One that it lets goes on
/// `<name>/on`.
#[test]
fn a_light_without_command_sends_nothing() {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let mut cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
    let light = |name: &str, command: bool| Light {
        name: name.into(),
        position: [0.3, 0.0, 0.2],
        yaw: 0.0,
        tilt: 0.0,
        kind: LightKind::Spot,
        colour: [255, 255, 255],
        lumens: 800.0,
        cone: 40.0,
        on_at_start: false,
        on: None,
        command,
        real: Wire::default(),
    };
    let RobotKind::Mobile(m) = &mut cfg.kind else {
        panic!("a wheeled robot");
    };
    m.lights = vec![light("front", false), light("back", true)];

    // The robot's end: it hears what comes on any light's topic.
    let port = std::net::TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port();
    let at = format!("tcp/127.0.0.1:{port}");
    let mut config = zenoh::Config::default();
    config
        .insert_json5("listen/endpoints", &format!("[{at:?}]"))
        .unwrap();
    let robot = zenoh::open(config).wait().unwrap();
    let heard = Arc::new(Mutex::new(Vec::<(String, bool)>::new()));
    let write = heard.clone();
    let _lights = robot
        .declare_subscriber("*/on")
        .callback(move |sample| {
            let key = sample.key_expr().as_str().to_owned();
            if let Ok(msg) = decode::<Bool>(&sample.payload().to_bytes()) {
                write.lock().unwrap().push((key, msg.data));
            }
        })
        .wait()
        .unwrap();

    let mut app = ToRobot::connect(
        &cfg,
        &Address {
            connect: Some(at),
            ..Default::default()
        },
    )
    .unwrap();
    let start = Instant::now();
    loop {
        assert!(!app.light("front", Some(true), None).unwrap());
        assert!(app.light("back", Some(true), None).unwrap());
        std::thread::sleep(Duration::from_millis(100));
        if !heard.lock().unwrap().is_empty() {
            break;
        }
        assert!(start.elapsed() < Duration::from_secs(20), "nothing came");
    }
    // Long enough for anything sent to the front light to come too.
    std::thread::sleep(Duration::from_millis(500));
    let heard = heard.lock().unwrap();
    assert!(
        heard.iter().all(|(key, on)| key == "back/on" && *on),
        "{heard:?}"
    );
}

/// A light whose table lets the app command it is dimmed on
/// `<name>/brightness`, a std_msgs/Float32 from 0 to 1.
#[test]
fn a_light_is_dimmed_on_its_brightness_topic() {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let mut cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
    let RobotKind::Mobile(m) = &mut cfg.kind else {
        panic!("a wheeled robot");
    };
    m.lights = vec![Light {
        name: "back".into(),
        position: [-0.3, 0.0, 0.2],
        yaw: 180.0,
        tilt: 0.0,
        kind: LightKind::Led,
        colour: [255, 0, 0],
        lumens: 50.0,
        cone: 120.0,
        on_at_start: false,
        on: None,
        command: true,
        real: Wire::default(),
    }];
    let port = std::net::TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port();
    let at = format!("tcp/127.0.0.1:{port}");
    let mut config = zenoh::Config::default();
    config
        .insert_json5("listen/endpoints", &format!("[{at:?}]"))
        .unwrap();
    let robot = zenoh::open(config).wait().unwrap();
    let heard = Arc::new(Mutex::new(Vec::<(String, f32)>::new()));
    let write = heard.clone();
    let _dims = robot
        .declare_subscriber("*/brightness")
        .callback(move |sample| {
            let key = sample.key_expr().as_str().to_owned();
            // The CDR header, then the number.
            let bytes = sample.payload().to_bytes();
            if let Some(b) = bytes.get(4..8) {
                let share = f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
                write.lock().unwrap().push((key, share));
            }
        })
        .wait()
        .unwrap();
    let mut app = ToRobot::connect(
        &cfg,
        &Address {
            connect: Some(at),
            ..Default::default()
        },
    )
    .unwrap();
    // Only from 0 to 1.
    assert!(app.brightness("back", 1.5).is_err());
    let start = Instant::now();
    while heard.lock().unwrap().is_empty() {
        assert!(app.brightness("back", 0.25).unwrap());
        std::thread::sleep(Duration::from_millis(100));
        assert!(start.elapsed() < Duration::from_secs(20), "nothing came");
    }
    let heard = heard.lock().unwrap();
    assert_eq!(heard[0], ("back/brightness".to_owned(), 0.25));
}

/// Polls until `done`.
fn wait(driver: &Driver, seconds: u64, mut done: impl FnMut(&Report) -> bool) -> Report {
    let start = Instant::now();
    loop {
        let report = driver.poll();
        assert_eq!(report.error, None);
        if done(&report) {
            return report;
        }
        assert!(start.elapsed() < Duration::from_secs(seconds), "too slow");
        std::thread::sleep(Duration::from_millis(20));
    }
}

/// The first joint of the arm whose joints have `prefix` in front.
fn first_joint(report: &Report, prefix: &str) -> Option<f64> {
    let joints = report.sensors.joints.as_ref()?;
    let name = format!("{prefix}joint_1");
    Some(joints.positions_of([name.as_str()])?[0])
}

/// A robot with two arms, its first on its right and the one called "left"
/// on its left. The left arm's moves go on left/joint_trajectory, and STOP
/// stops it where it is.
#[test]
fn an_extra_arm_moves_on_its_own_topics_and_stops() {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let mut cfg = RobotConfig::load(format!("{root}/robots/amr_arm.toml")).unwrap();
    let RobotKind::Mobile(m) = &mut cfg.kind else {
        panic!("a wheeled robot");
    };
    let first = m.arm.as_mut().expect("an arm");
    first.mount = [0.15, -0.15, 0.29];
    let mut left = first.clone();
    left.name = "left".into();
    left.mount = [0.15, 0.15, 0.29];
    m.more_arms.push(left);
    let home = cfg.carried_arm().expect("an arm").home.clone();
    let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
    let (_practice, cfg, address) = Practice::start(&cfg, &scene).unwrap();
    let driver = Driver::listen(&cfg, &address, None).unwrap();
    driver.drive(Terms {
        obstacles: scene.obstacles(&cfg).unwrap(),
        keep_out: scene.keep_out(),
        steep: Vec::new(),
        stands_at: None,
        map: None,
        find: false,
        cfg,
    });
    let both = |r: &Report| {
        let heard = r.driving && r.silence.is_some_and(|s| s < 0.5);
        heard && first_joint(r, "").is_some() && first_joint(r, "left/").is_some()
    };
    wait(&driver, 20, both);

    // A long turn of the left arm's first joint.
    let mut out = home.clone();
    out[0] += 2.0;
    driver.add_pose("left/out", &out);
    driver.go(vec![Step::Pose(Words::new("left/out").unwrap())]);
    let moving = wait(&driver, 20, |r| {
        first_joint(r, "left/").is_some_and(|q| q > home[0] + 0.1)
    });
    // Only the left arm moves.
    let right = first_joint(&moving, "").unwrap();
    assert!(
        (right - home[0]).abs() < 0.03,
        "the first arm turned: {right}"
    );

    // STOP: it stays where it was stopped, well short of the pose.
    driver.stop();
    std::thread::sleep(Duration::from_secs(1));
    let stopped = first_joint(&driver.poll(), "left/").unwrap();
    std::thread::sleep(Duration::from_secs(1));
    let later = first_joint(&driver.poll(), "left/").unwrap();
    assert!(stopped < home[0] + 1.8, "it went on to {stopped}");
    assert!((later - stopped).abs() < 0.03, "{stopped} then {later}");
}

/// The left arm's gripper closes from what comes on its own topic, here one
/// that its `topics` table gives, as the practice robot hears it.
#[test]
fn an_extra_arms_gripper_closes_on_its_own_topic() {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let mut cfg = RobotConfig::load(format!("{root}/robots/amr_arm.toml")).unwrap();
    let RobotKind::Mobile(m) = &mut cfg.kind else {
        panic!("a wheeled robot");
    };
    let first = m.arm.as_mut().expect("an arm");
    first.mount = [0.15, -0.15, 0.29];
    let mut left = first.clone();
    left.name = "left".into();
    left.mount = [0.15, 0.15, 0.29];
    left.topics = Some(ArmTopics {
        gripper: Some("left_hand/joint_trajectory".into()),
        ..Default::default()
    });
    m.more_arms.push(left);
    let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
    let (_practice, cfg, address) = Practice::start(&cfg, &scene).unwrap();
    let driver = Driver::listen(&cfg, &address, None).unwrap();
    driver.drive(Terms {
        obstacles: scene.obstacles(&cfg).unwrap(),
        keep_out: scene.keep_out(),
        steep: Vec::new(),
        stands_at: None,
        map: None,
        find: false,
        cfg,
    });
    let finger = |r: &Report| -> Option<f64> {
        let joints = r.sensors.joints.as_ref()?;
        Some(joints.positions_of(["left/finger_left_joint"])?[0])
    };
    wait(&driver, 20, |r| r.driving && finger(r).is_some());
    driver.other_arm_tool("left", Command::Gripper(true));
    // From open, 0.05, towards closed, 0.036.
    wait(&driver, 20, |r| finger(r).is_some_and(|q| q < 0.042));
}
