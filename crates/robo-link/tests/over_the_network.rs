//! Brain and robot in separate sessions, talking over a real TCP connection.

use robo_brain::{State, make_brain};
use robo_link::{Address, RobotLink, ToBrain, ToRobot};
use robo_msgs::{Pose, RobotConfig};
use robo_sim::{Scene, Simulation};
use std::time::{Duration, Instant};

#[test]
fn a_mission_over_tcp_with_a_digital_twin() {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
    let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
    let at = Some("tcp/127.0.0.1:17447".to_string());
    let ns = || "robot1".to_string();
    let to_brain = ToBrain::connect(
        &cfg,
        &Address {
            listen: at.clone(),
            connect: None,
            namespace: ns(),
        },
    )
    .unwrap();
    let mut to_robot = ToRobot::connect(
        &cfg,
        &Address {
            connect: at,
            listen: None,
            namespace: ns(),
        },
    )
    .unwrap();

    let mut robot = Simulation::new(&cfg, &scene).unwrap();
    let mut twin = Simulation::new(&cfg, &scene).unwrap();
    let mut brain = make_brain(&cfg).unwrap();
    brain.set_goal(Pose::at([2.0, 1.0, 0.0]));
    let start = Instant::now();
    let mut ticks = 0;
    while brain.state() != State::Reached {
        assert!(
            start.elapsed() < Duration::from_secs(30),
            "ended {:?}",
            brain.state()
        );
        for _ in 0..12 {
            if let Some(cmd) = to_brain.command() {
                robot.command(&cmd).unwrap();
            }
            if let Some(s) = robot.step() {
                to_brain.send(&s).unwrap();
            }
        }
        std::thread::sleep(Duration::from_millis(15));
        let sensors = to_robot.sensors();
        twin.mirror(&sensors);
        ticks += 1;
        let now = ticks as f64 * 0.05;
        brain.sense(&sensors, now);
        if let Some(cmd) = brain.think(now) {
            to_robot.send(&cmd).unwrap();
        }
    }
    let [x, y, _] = robot.truth().pose.position;
    assert!((x - 2.0).hypot(y - 1.0) < 0.15, "{x} {y}");
    let [tx, ty, _] = twin.truth().pose.position;
    assert!(
        (x - tx).hypot(y - ty) < 0.1,
        "the twin is at {tx} {ty}, the robot at {x} {y}"
    );
}

/// A ROS robot with a map of its own, such as from slam_toolbox, and the
/// place on it where it stands, such as from AMCL.
#[test]
fn the_robots_own_map_lies_where_the_robot_says_it_is() {
    use robo_link::Driver;
    use robo_msgs::{Header, MapMetaData, OccupancyGrid, PoseWithCovarianceStamped, encode};
    use zenoh::Wait;

    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let mut cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
    cfg.topics.pose = "amcl_pose".into();
    cfg.topics.map = "map".into();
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

    // On its map, the robot stands at 1, 2 and faces along y. A wall runs
    // along y = 3, one metre ahead of it, from x = -1 to 5.
    let half = std::f64::consts::FRAC_PI_4;
    let located = PoseWithCovarianceStamped {
        header: Header::new(0.0, "map"),
        pose: Pose {
            position: [1.0, 2.0, 0.0],
            orientation: [0.0, 0.0, half.sin(), half.cos()],
        },
        ..Default::default()
    };
    let map = OccupancyGrid {
        header: Header::new(0.0, "map"),
        info: MapMetaData {
            resolution: 0.1,
            width: 60,
            height: 1,
            origin: Pose {
                position: [-1.0, 2.95, 0.0],
                orientation: [0.0, 0.0, 0.0, 1.0],
            },
            ..Default::default()
        },
        data: vec![100; 60],
    };
    // In the scene, the robot stands at -3, 0 and faces along x.
    let driver = Driver::listen(
        &cfg,
        &Address {
            connect: Some(at),
            ..Default::default()
        },
        Some([-3.0, 0.0, 0.0]),
    )
    .unwrap();
    let start = Instant::now();
    let report = loop {
        robot
            .put("amcl_pose", encode(&located).unwrap())
            .wait()
            .unwrap();
        robot.put("map", encode(&map).unwrap()).wait().unwrap();
        std::thread::sleep(Duration::from_millis(100));
        let report = driver.poll();
        assert_eq!(report.error, None);
        if report.robot_map == Some(true) && !report.view.map.is_empty() {
            break report;
        }
        assert!(start.elapsed() < Duration::from_secs(20), "no map");
    };
    // So the wall is one metre ahead in the scene too: across x = -2, from
    // y = -4 to 2.
    let walls = &report.view.map;
    assert!(walls.len() > 30, "{walls:?}");
    for &[x, y] in walls.iter() {
        assert!((x + 2.0).abs() < 0.15 && (-4.15..2.15).contains(&y), "{x} {y}");
    }
}

/// What a ROS 2 robot tells about itself: its description and its topics, as
/// the Zenoh bridge on it passes them on.
#[test]
fn a_robot_tells_what_it_is() {
    use robo_link::Offer;
    use robo_msgs::{Text, encode};
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, Ordering};
    use zenoh::Wait;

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
    // The bridge says so when the robot listens to a topic.
    let _token = robot
        .liveliness()
        .declare_token("@/robot/@ros2_lv/MS/cmd_vel/geometry_msgs§msg§Twist/default")
        .wait()
        .unwrap();
    let urdf = r#"<robot name="little_one"><link name="base_link"/></robot>"#;
    let description = encode(&Text { data: urdf.into() }).unwrap();
    let stop = Arc::new(AtomicBool::new(false));
    let (sender, done) = (robot.clone(), stop.clone());
    let talking = std::thread::spawn(move || {
        while !done.load(Ordering::Relaxed) {
            sender
                .put("robot_description", description.clone())
                .wait()
                .unwrap();
            std::thread::sleep(Duration::from_millis(100));
        }
    });
    let address = Address {
        connect: Some(at),
        ..Default::default()
    };
    let wait = Duration::from_secs(10);
    let told = robo_link::describe(&address, wait).unwrap();
    stop.store(true, Ordering::Relaxed);
    talking.join().unwrap();
    assert_eq!(told.urdf.as_deref(), Some(urdf));
    let listens = Offer {
        topic: "cmd_vel".into(),
        kind: "geometry_msgs/msg/Twist".into(),
        listens: true,
    };
    assert!(told.offers.contains(&listens), "{:?}", told.offers);
}

#[test]
fn tf_costmaps_and_where_the_robot_stands() {
    use robo_msgs::{
        Header, OccupancyGrid, PoseWithCovarianceStamped, TfMessage, Transform, TransformStamped,
        decode, encode,
    };
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Mutex};
    use zenoh::Wait;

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
    let told = Arc::new(Mutex::new(None));
    let write = told.clone();
    let _heard = robot
        .declare_subscriber("initialpose")
        .callback(move |sample| {
            let msg = decode::<PoseWithCovarianceStamped>(&sample.payload().to_bytes());
            *write.lock().unwrap() = msg.ok();
        })
        .wait()
        .unwrap();
    let laser = TfMessage {
        transforms: vec![TransformStamped {
            header: Header::new(0.0, "base_link"),
            child_frame_id: "laser".into(),
            transform: Transform {
                translation: [0.2, 0.0, 0.3],
                rotation: [0.0, 0.0, 0.0, 1.0],
            },
        }],
    };
    let mut grid = OccupancyGrid::default();
    grid.header.frame_id = "map".into();
    grid.info.resolution = 0.1;
    (grid.info.width, grid.info.height) = (2, 1);
    grid.data = vec![100, 0];
    let (laser, grid) = (encode(&laser).unwrap(), encode(&grid).unwrap());
    let stop = Arc::new(AtomicBool::new(false));
    let (sender, done) = (robot.clone(), stop.clone());
    let talking = std::thread::spawn(move || {
        while !done.load(Ordering::Relaxed) {
            sender.put("tf_static", laser.clone()).wait().unwrap();
            let costmap = "global_costmap/costmap";
            sender.put(costmap, grid.clone()).wait().unwrap();
            std::thread::sleep(Duration::from_millis(100));
        }
    });
    let text = include_str!("../../../robots/amr.toml");
    let mut cfg = RobotConfig::parse(text).unwrap();
    cfg.topics.costmap = "global_costmap/costmap".into();
    let address = Address {
        connect: Some(at),
        ..Default::default()
    };
    let mut link = ToRobot::connect(&cfg, &address).unwrap();
    let start = Instant::now();
    let (mut frames, mut costmap) = (None, None);
    while (frames.is_none() || costmap.is_none()) && start.elapsed().as_secs() < 10 {
        std::thread::sleep(Duration::from_millis(50));
        frames = frames.or_else(|| link.frames());
        let [global, _] = link.costmaps();
        costmap = costmap.or(global);
    }
    stop.store(true, Ordering::Relaxed);
    talking.join().unwrap();
    let place = frames.unwrap().place("laser", "base_link").unwrap();
    assert!((place.translation.vector.x - 0.2).abs() < 1e-9);
    assert_eq!(costmap.unwrap().data, [100, 0]);
    let mut pose = PoseWithCovarianceStamped::default();
    pose.pose.position = [1.0, 2.0, 0.0];
    link.set_pose(&pose).unwrap();
    let start = Instant::now();
    while told.lock().unwrap().is_none() && start.elapsed().as_secs() < 10 {
        std::thread::sleep(Duration::from_millis(50));
    }
    let told = told.lock().unwrap().clone().expect("initialpose arrived");
    assert_eq!(told.pose.position, [1.0, 2.0, 0.0]);
}
