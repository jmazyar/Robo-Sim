//! Brain and robot in separate sessions, talking over a real TCP connection.

use robo_brain::{State, make_brain};
use robo_link::{Address, Navigation, RobotLink, ToBrain, ToRobot};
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
        assert!(
            (x + 2.0).abs() < 0.15 && (-4.15..2.15).contains(&y),
            "{x} {y}"
        );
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

/// Waits up to ten seconds for the robot's own navigation to be `want`.
fn wait_for(link: &mut ToRobot, want: Navigation) -> Option<Navigation> {
    let start = Instant::now();
    loop {
        let now = link.navigation();
        if now.as_ref() == Some(&want) || start.elapsed().as_secs() >= 10 {
            return now;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

#[test]
fn nav2_takes_goals_and_tells_how_they_go() {
    use robo_msgs::{
        GoalAnswer, GoalInfo, GoalStatus, GoalStatusArray, NavigateToPose, Odometry, PoseStamped,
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
    // Nav2's action, as the Zenoh bridge offers it.
    let goals = Arc::new(Mutex::new(Vec::<NavigateToPose>::new()));
    let write = goals.clone();
    let _answers = robot
        .declare_queryable("navigate_to_pose/_action/send_goal")
        .callback(move |query| {
            let goal = query.payload().map(|p| decode(&p.to_bytes()));
            if let Some(Ok(goal)) = goal {
                write.lock().unwrap().push(goal);
            }
            let answer = GoalAnswer {
                accepted: true,
                ..Default::default()
            };
            let answer = encode(&answer).unwrap();
            let key = query.key_expr().clone();
            query.reply(key, answer).wait().unwrap();
        })
        .wait()
        .unwrap();
    let cancelled = Arc::new(Mutex::new(None));
    let write = cancelled.clone();
    let _cancels = robot
        .declare_queryable("navigate_to_pose/_action/cancel_goal")
        .callback(move |query| {
            let info = query.payload().map(|p| decode::<GoalInfo>(&p.to_bytes()));
            *write.lock().unwrap() = info.and_then(Result::ok);
        })
        .wait()
        .unwrap();
    let stop = Arc::new(AtomicBool::new(false));
    let (sender, done, sent) = (robot.clone(), stop.clone(), goals.clone());
    let talking = std::thread::spawn(move || {
        let odom = encode(&Odometry::default()).unwrap();
        while !done.load(Ordering::Relaxed) {
            sender.put("odom", odom.clone()).wait().unwrap();
            // The first goal is reached at once, the others take long.
            let first = sent.lock().unwrap().first().map(|g| g.goal_id);
            if let Some(goal_id) = first {
                let status = GoalStatus {
                    goal_info: GoalInfo {
                        goal_id,
                        ..Default::default()
                    },
                    status: GoalStatus::SUCCEEDED,
                };
                let msg = GoalStatusArray {
                    status_list: vec![status],
                };
                let topic = "navigate_to_pose/_action/status";
                sender.put(topic, encode(&msg).unwrap()).wait().unwrap();
            }
            std::thread::sleep(Duration::from_millis(50));
        }
    });
    let text = include_str!("../../../robots/amr.toml");
    let cfg = RobotConfig::parse(text).unwrap();
    let address = Address {
        connect: Some(at),
        ..Default::default()
    };
    let mut link = ToRobot::connect(&cfg, &address).unwrap();
    let start = Instant::now();
    while link.sensors().odom.is_none() && start.elapsed().as_secs() < 10 {
        std::thread::sleep(Duration::from_millis(50));
    }
    let mut goal = PoseStamped::default();
    goal.header.frame_id = "map".into();
    goal.pose = Pose::at([3.0, 1.0, 0.0]);
    link.navigate(&goal).unwrap();
    let now = wait_for(&mut link, Navigation::Reached);
    assert_eq!(now, Some(Navigation::Reached));
    goal.pose = Pose::at([0.0, 2.0, 0.0]);
    link.navigate(&goal).unwrap();
    let now = wait_for(&mut link, Navigation::Moving);
    assert_eq!(now, Some(Navigation::Moving));
    link.cancel_navigation();
    let start = Instant::now();
    while cancelled.lock().unwrap().is_none() && start.elapsed().as_secs() < 10 {
        std::thread::sleep(Duration::from_millis(50));
    }
    stop.store(true, Ordering::Relaxed);
    talking.join().unwrap();
    let goals = goals.lock().unwrap();
    assert_eq!(goals.len(), 2);
    assert_eq!(goals[0].pose.header.frame_id, "map");
    assert_eq!(goals[0].pose.pose.position, [3.0, 1.0, 0.0]);
    assert_ne!(goals[0].goal_id, goals[1].goal_id);
    let cancelled = *cancelled.lock().unwrap();
    assert_eq!(cancelled.map(|c| c.goal_id), Some(goals[1].goal_id));
}

/// MoveIt behind the Zenoh bridge: it takes goals in joint values, and tells
/// why it gave up on one.
#[test]
fn moveit_takes_goals_and_tells_why_it_gave_up() {
    use robo_msgs::moveit::{LINE_PLANNER, MoveGroupGoal, MoveGroupResult};
    use robo_msgs::{
        GoalAnswer, GoalInfo, GoalStatus, GoalStatusArray, JointState, decode, encode,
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
    // MoveIt's action, as the Zenoh bridge offers it.
    let goals = Arc::new(Mutex::new(Vec::<MoveGroupGoal>::new()));
    let write = goals.clone();
    let _answers = robot
        .declare_queryable("move_action/_action/send_goal")
        .callback(move |query| {
            let goal = query.payload().map(|p| decode(&p.to_bytes()));
            if let Some(Ok(goal)) = goal {
                write.lock().unwrap().push(goal);
            }
            let answer = GoalAnswer {
                accepted: true,
                ..Default::default()
            };
            let answer = encode(&answer).unwrap();
            let key = query.key_expr().clone();
            query.reply(key, answer).wait().unwrap();
        })
        .wait()
        .unwrap();
    let _results = robot
        .declare_queryable("move_action/_action/get_result")
        .callback(|query| {
            let result = MoveGroupResult {
                status: GoalStatus::ABORTED,
                error_code: -12,
            };
            let result = encode(&result).unwrap();
            let key = query.key_expr().clone();
            query.reply(key, result).wait().unwrap();
        })
        .wait()
        .unwrap();
    let stop = Arc::new(AtomicBool::new(false));
    let (sender, done, sent) = (robot.clone(), stop.clone(), goals.clone());
    let talking = std::thread::spawn(move || {
        let joints = encode(&JointState::default()).unwrap();
        while !done.load(Ordering::Relaxed) {
            sender.put("joint_states", joints.clone()).wait().unwrap();
            // The first goal is reached, the second is not.
            let ids: Vec<_> = sent.lock().unwrap().iter().map(|g| g.goal_id).collect();
            let status_list = (ids.iter().zip([GoalStatus::SUCCEEDED, GoalStatus::ABORTED]))
                .map(|(&goal_id, status)| GoalStatus {
                    goal_info: GoalInfo {
                        goal_id,
                        ..Default::default()
                    },
                    status,
                })
                .collect();
            let msg = GoalStatusArray { status_list };
            let topic = "move_action/_action/status";
            sender.put(topic, encode(&msg).unwrap()).wait().unwrap();
            std::thread::sleep(Duration::from_millis(50));
        }
    });
    let text = include_str!("../../../robots/arm6.toml");
    let cfg = RobotConfig::parse(text).unwrap();
    let address = Address {
        connect: Some(at),
        ..Default::default()
    };
    let mut link = ToRobot::connect(&cfg, &address).unwrap();
    let start = Instant::now();
    while link.sensors().joints.is_none() && start.elapsed().as_secs() < 10 {
        std::thread::sleep(Duration::from_millis(50));
    }
    let joints = JointState {
        name: vec!["a".into(), "b".into()],
        position: vec![0.5, -0.25],
        ..Default::default()
    };
    link.move_arm(&joints, false).unwrap();
    let now = wait_for(&mut link, Navigation::Reached);
    assert_eq!(now, Some(Navigation::Reached));
    link.move_arm(&joints, true).unwrap();
    let start = Instant::now();
    let mut now = link.navigation();
    while !matches!(now, Some(Navigation::Failed(_))) && start.elapsed().as_secs() < 10 {
        std::thread::sleep(Duration::from_millis(50));
        now = link.navigation();
    }
    stop.store(true, Ordering::Relaxed);
    talking.join().unwrap();
    assert!(
        matches!(&now, Some(Navigation::Failed(why)) if why.contains("in the way")),
        "{now:?}"
    );
    let goals = goals.lock().unwrap();
    assert_eq!(goals.len(), 2);
    let (go, line) = (&goals[0].request, &goals[1].request);
    assert_eq!(go.group_name, "manipulator");
    let constraints = &go.goal_constraints[0].joint_constraints;
    assert_eq!(constraints[1].joint_name, "b");
    assert_eq!(constraints[1].position, -0.25);
    assert_eq!(go.planner_id, "");
    assert_eq!(line.planner_id, LINE_PLANNER);
}

/// A wheeled robot that carries an arm: one connection takes its velocities
/// and its arm's moves, and passes on the arm's joints, not its wheels'.
#[test]
fn one_connection_drives_the_base_and_moves_the_arm() {
    use robo_msgs::{Command, JointState, JointTrajectory, Sensors, Twist};

    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let text = std::fs::read_to_string(format!("{root}/robots/amr.toml")).unwrap();
    // A literal string, as Windows' paths have backslashes.
    let arm = format!(
        "\n[type.mobile.arm]\nurdf = '{root}/robots/arm6.urdf'\ntool_link = \"tool0\"\n\
         home = [0.0, 0.5, 1.4, 0.0, 1.2, 0.0]\nspeed = 0.5\nmount = [0.2, 0.0, 0.25]\n"
    );
    let cfg = RobotConfig::parse(&(text + &arm)).unwrap();
    let port = std::net::TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port();
    let at = format!("tcp/127.0.0.1:{port}");
    let robot_side = Address {
        listen: Some(at.clone()),
        ..Default::default()
    };
    let to_brain = ToBrain::connect(&cfg, &robot_side).unwrap();
    let brain_side = Address {
        connect: Some(at),
        ..Default::default()
    };
    let mut to_robot = ToRobot::connect(&cfg, &brain_side).unwrap();
    let drive = Command::Velocity(Twist {
        linear: [0.3, 0.0, 0.0],
        angular: [0.0; 3],
    });
    let reach = Command::Trajectory(JointTrajectory {
        joint_names: vec!["joint_1".into()],
        ..Default::default()
    });
    let measured = Sensors {
        joints: Some(JointState {
            name: ["left_wheel", "joint_1", "joint_2"]
                .map(String::from)
                .into(),
            position: vec![5.0, 0.1, 0.2],
            ..Default::default()
        }),
        ..Default::default()
    };
    let (mut drove, mut reached, mut joints) = (false, false, None);
    let start = Instant::now();
    while !(drove && reached && joints.is_some()) {
        assert!(
            start.elapsed() < Duration::from_secs(20),
            "{drove} {reached}"
        );
        to_robot.send(&drive).unwrap();
        to_robot.send(&reach).unwrap();
        to_brain.send(&measured).unwrap();
        std::thread::sleep(Duration::from_millis(50));
        // One command per call.
        while let Some(command) = to_brain.command() {
            drove |= command == drive;
            reached |= command == reach;
        }
        joints = to_robot.sensors().joints.or(joints);
    }
    let joints = joints.unwrap();
    assert_eq!(joints.name, ["joint_1", "joint_2"]);
    assert_eq!(joints.position, [0.1, 0.2]);
}
