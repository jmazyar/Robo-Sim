//! The way to a real robot, with a virtual one at the other end.

use robo_link::{Driver, Practice, Report, Terms};
use robo_msgs::{Pose, RobotConfig, RobotKind, Step, Twist};
use robo_sim::Scene;
use std::time::{Duration, Instant};

/// Polls until `done`, as the window does.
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

#[test]
fn listens_first_and_then_drives_to_the_same_places() {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
    let mut scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
    // The robot itself counts from 0, 0.
    scene.start = [-2.0, 1.0, 60.0];
    let at = scene.start_radians().map(f64::from);
    let (practice, mut cfg, address) = Practice::start(&cfg, &scene).unwrap();
    let driver = Driver::listen(&cfg, &address, Some(at)).unwrap();
    let near = |r: &Report, to: [f64; 2], d: f64| {
        let p = r.view.pose.map(|p| p.position);
        p.is_some_and(|p| (p[0] - to[0]).hypot(p[1] - to[1]) < d)
    };
    let seen = wait(&driver, 20, |r| r.rates[0] > 20.0 && r.rates[1] > 5.0);
    assert!(near(&seen, [-2.0, 1.0], 0.05) && !seen.driving);

    // Nothing moves while it only listens.
    driver.go(vec![Step::Go(Pose::at([0.0, 0.0, 0.0]))]);
    driver.manual(Twist {
        linear: [0.5, 0.0, 0.0],
        ..Default::default()
    });
    std::thread::sleep(Duration::from_secs(1));
    let still = driver.poll();
    assert!(near(&still, [-2.0, 1.0], 0.05) && still.goal.is_none());

    let terms = |cfg: &RobotConfig| Terms {
        obstacles: scene.obstacles(cfg).unwrap(),
        keep_out: scene.keep_out(),
        steep: Vec::new(),
        stands_at: None,
        map: None,
        find: false,
        cfg: cfg.clone(),
    };
    driver.drive(Terms {
        stands_at: Some(at),
        ..terms(&cfg)
    });
    wait(&driver, 5, |r| r.driving);
    // Two stops, one after the other, in the scene's coordinates.
    driver.go(vec![
        Step::Go(Pose::at([-1.0, 1.5, 0.0])),
        Step::Go(Pose::at([-1.0, 0.0, 0.0])),
    ]);
    wait(&driver, 20, |r| near(r, [-1.0, 1.5], 0.3));
    let end = wait(&driver, 20, |r| {
        r.goal.is_none() && near(r, [-1.0, 0.0], 0.3)
    });
    assert!(end.later.is_empty());

    // By hand it keeps to its speed limit too.
    cfg.slow_down(0.2);
    driver.drive(terms(&cfg));
    let mut fastest = 0f64;
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(2) {
        driver.manual(Twist {
            linear: [1.0, 0.0, 0.0],
            ..Default::default()
        });
        if let Some(odom) = driver.poll().sensors.odom {
            fastest = fastest.max(odom.twist.linear[0]);
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    assert!((0.15..0.3).contains(&fastest), "{fastest} m/s");

    // Without a window that polls, it stops by itself.
    driver.go(vec![Step::Go(Pose::at([8.0, 0.0, 0.0]))]);
    std::thread::sleep(Duration::from_millis(3500));
    let report = driver.poll();
    assert!(report.error.unwrap().contains("did not respond"));
    assert!(report.goal.is_none());
    // The step failed, which is said once.
    let failed = report.failed.unwrap_or_default();
    assert!(failed.contains("did not respond"), "{failed}");
    assert_eq!(driver.poll().failed, None);

    // When the robot falls silent, the mission ends.
    driver.go(vec![Step::Go(Pose::at([8.0, 0.0, 0.0]))]);
    wait(&driver, 5, |r| r.goal.is_some());
    drop(practice);
    let start = Instant::now();
    let mut failed = None;
    let error = loop {
        let report = driver.poll();
        failed = failed.or(report.failed);
        if let Some(error) = report.error {
            break error;
        }
        assert!(start.elapsed() < Duration::from_secs(10));
        std::thread::sleep(Duration::from_millis(20));
    };
    assert!(error.contains("Nothing was heard"), "{error}");
    assert!(failed.is_some_and(|why| why.contains("Nothing was heard")));
    assert!(driver.poll().goal.is_none());
    // Nor is it given new steps then: they fail at once.
    driver.go(vec![Step::Go(Pose::at([8.0, 0.0, 0.0]))]);
    std::thread::sleep(Duration::from_millis(500));
    let report = driver.poll();
    assert!(report.goal.is_none());
    let failed = report.failed.unwrap_or_default();
    assert!(failed.contains("not given the order"), "{failed}");
}

/// Two virtual robots at once, each with a driver of its own, as the app
/// connects several real robots.
#[test]
fn two_robots_are_driven_apart() {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let amr = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
    let mut scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
    // Two metres apart, each under a namespace of its own.
    let mut connect = |y: f32, namespace: &str| {
        scene.start = [0.0, y, 0.0];
        let (practice, cfg, address) = Practice::start_as(&amr, &scene, namespace).unwrap();
        let at = scene.start_radians().map(f64::from);
        let driver = Driver::listen(&cfg, &address, Some(at)).unwrap();
        driver.drive(Terms {
            obstacles: scene.obstacles(&cfg).unwrap(),
            keep_out: scene.keep_out(),
            steep: Vec::new(),
            stands_at: Some(at),
            map: None,
            find: false,
            cfg,
        });
        (practice, driver)
    };
    let (_first, one) = connect(0.0, "first");
    let (second, two) = connect(2.0, "second");
    let near = |r: &Report, to: [f64; 2], d: f64| {
        let p = r.view.pose.map(|p| p.position);
        p.is_some_and(|p| (p[0] - to[0]).hypot(p[1] - to[1]) < d)
    };
    // Both are polled all the time, as the window does.
    let both = |until: &mut dyn FnMut(&Report, &Report) -> bool| {
        let start = Instant::now();
        loop {
            let (a, b) = (one.poll(), two.poll());
            assert_eq!(a.error, None);
            if until(&a, &b) {
                return;
            }
            assert!(start.elapsed() < Duration::from_secs(30), "too slow");
            std::thread::sleep(Duration::from_millis(20));
        }
    };
    both(&mut |a: &Report, b: &Report| {
        let driving = a.driving && b.driving;
        driving && near(a, [0.0, 0.0], 0.05) && near(b, [0.0, 2.0], 0.05)
    });

    // A goal for the second moves only the second.
    two.go(vec![Step::Go(Pose::at([1.5, 2.0, 0.0]))]);
    both(&mut |a: &Report, b: &Report| {
        assert!(near(a, [0.0, 0.0], 0.1), "the first moved");
        b.goal.is_none() && near(b, [1.5, 2.0], 0.3)
    });

    // The second falls silent: the first goes on.
    drop(second);
    one.go(vec![Step::Go(Pose::at([1.0, 0.0, 0.0]))]);
    both(&mut |a: &Report, b: &Report| {
        let silent = b.silence.is_some_and(|s| s > 1.0);
        silent && a.goal.is_none() && near(a, [1.0, 0.0], 0.3)
    });
    assert!(one.poll().silence.is_some_and(|s| s < 1.0));
}

/// A step for an arm fails at once on a robot without one, and so does one
/// that the arm gives up on, rather than wait for ever. The steps after it
/// are dropped.
#[test]
fn arm_steps_that_cannot_be_done_fail() {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let fails = |cfg: &RobotConfig, scene: &str| {
        let scene = Scene::load(format!("{root}/scenes/{scene}.toml")).unwrap();
        let (_practice, cfg, address) = Practice::start(cfg, &scene).unwrap();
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
        wait(&driver, 20, |r| {
            r.driving && r.silence.is_some_and(|s| s < 0.5)
        });
        driver.go(vec![Step::Grip(true), Step::Wait(1.0)]);
        let start = Instant::now();
        loop {
            let report = driver.poll();
            if let Some(why) = report.failed {
                assert!(report.goal.is_none() && report.later.is_empty());
                return why;
            }
            assert!(start.elapsed() < Duration::from_secs(20), "too slow");
            std::thread::sleep(Duration::from_millis(20));
        }
    };
    let amr = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
    assert_eq!(fails(&amr, "empty"), "This robot has no arm.");
    let mut arm = RobotConfig::load(format!("{root}/robots/arm6.toml")).unwrap();
    if let RobotKind::Arm(a) = &mut arm.kind {
        a.gripper = None;
    }
    let why = fails(&arm, "workcell");
    assert!(why.contains("gripper"), "{why}");
}
