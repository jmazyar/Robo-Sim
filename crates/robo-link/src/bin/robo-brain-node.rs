//! The brain on its own, for a robot's onboard computer.

use clap::Parser;
use nalgebra::Isometry2;
use robo_brain::{GridMap, State, make_brain};
use robo_link::Address;
use robo_msgs::{Pose, RobotConfig, RobotKind, say};
use robo_sim::Scene;
use std::path::PathBuf;
use std::time::{Duration, Instant};

/// Drives a robot, real or simulated, over the network.
///
/// Goals come from --goal or from the robot's goal topic. If this program
/// stops, commands stop too, and the robot's own command timeout halts it.
#[derive(Parser)]
struct Args {
    /// The robot file, such as robots/amr.toml
    robot: PathBuf,
    /// Where to go first: x,y or x,y,z in metres
    #[arg(
        long,
        value_delimiter = ',',
        allow_negative_numbers = true,
        num_args = 1
    )]
    goal: Vec<f64>,
    /// For a wheeled or walking robot that carries an arm: then move the
    /// arm's tool to x,y,z in metres, along a straight line, while the robot
    /// stands still. After --goal, if both are given.
    #[arg(
        long,
        value_delimiter = ',',
        allow_negative_numbers = true,
        num_args = 1
    )]
    reach: Vec<f64>,
    /// A scene file with the fixed obstacles around the robot. Arms and robots
    /// without a laser scanner need it to avoid them.
    #[arg(long)]
    scene: Option<PathBuf>,
    /// A map saved before, by this program or by ROS (map.yaml). Positions
    /// are then on that map.
    #[arg(long)]
    map: Option<PathBuf>,
    /// Find out on --map where the robot stands, instead of assuming that it
    /// stands where the map was started
    #[arg(long, requires = "map")]
    find: bool,
    /// Save the map that the robot draws as this file (YAML and an image) when
    /// the goal is reached with --once, and every 10 seconds
    #[arg(long)]
    save_map: Option<PathBuf>,
    /// Quit when the goal is reached. Drones land first.
    #[arg(long)]
    once: bool,
    /// Fraction of the robot's speed limits to use. Start low on real hardware.
    #[arg(long, default_value_t = 1.0)]
    speed: f64,
    /// Address of the robot or its Zenoh bridge, such as tcp/192.168.1.20:7447.
    /// Robots that do not use ROS 2 have other addresses; see the documentation.
    #[arg(long)]
    connect: Option<String>,
    /// Wait for the robot on this address instead, such as tcp/0.0.0.0:7447
    #[arg(long)]
    listen: Option<String>,
    /// Put before every topic name, to tell several robots apart
    #[arg(long, default_value = "")]
    namespace: String,
    /// Only list the topics that the robot sends and receives, and quit
    #[arg(long)]
    topics: bool,
}

fn main() -> anyhow::Result<()> {
    let args = Args::parse();
    anyhow::ensure!(
        args.speed > 0.0 && args.speed <= 1.0,
        "--speed must be above 0 and at most 1"
    );
    let mut cfg = RobotConfig::load(&args.robot)?;
    cfg.slow_down(args.speed);
    let mut brain = make_brain(&cfg)?;
    if let Some(scene) = &args.scene {
        let scene = Scene::load(scene)?;
        brain.set_obstacles(&scene.obstacles(&cfg)?);
        brain.set_keep_out(&scene.zones_kept_out());
        brain.set_steep(&scene.steep_for(&cfg));
    }
    if let Some(map) = &args.map {
        brain.set_map(GridMap::load(map)?);
        if args.find {
            brain.find_position();
        }
    }
    let save = |brain: &dyn robo_brain::Brain| {
        if let (Some(file), Some(map)) = (&args.save_map, brain.map())
            && let Err(e) = map.save(file)
        {
            say!("The map was not saved: {e:#}");
        }
    };
    // A real robot: the scene's true map and position do not exist.
    cfg.navigation.check_real()?;
    let mut robot = robo_link::connect(
        &cfg,
        &Address {
            connect: args.connect,
            listen: args.listen,
            namespace: args.namespace,
        },
    )?;
    if args.topics {
        std::thread::sleep(Duration::from_secs(3));
        for o in robot.offers() {
            let way = if o.listens { "receives" } else { "sends" };
            say!("{way:9} {} ({})", o.topic, o.kind);
        }
        return Ok(());
    }
    let goal = point(&args.goal, "--goal")?;
    let mut reach = point(&args.reach, "--reach")?;
    anyhow::ensure!(
        reach.is_none() || cfg.carried_arm().is_some(),
        "--reach is for a robot that carries an arm. An arm robot goes there with --goal."
    );
    if let Some(at) = goal {
        brain.set_goal(match cfg.kind {
            RobotKind::Arm(_) => tool_down(at),
            _ => Pose::at(at),
        });
    } else if let Some(at) = reach.take() {
        brain.set_line(tool_down(at));
    }
    say!("{}: waiting for sensor data", cfg.name);

    let start = Instant::now();
    let (mut state, mut status) = (None, None);
    let (mut landing, mut reported) = (false, 0.0);
    let mut next = start;
    let (mut told_map, mut told_no_pose) = (false, false);
    for tick in 0u64.. {
        let now = start.elapsed().as_secs_f64();
        let sensors = robot.sensors();
        if let Some(odom) = &sensors.odom
            && now - reported >= 1.0
        {
            reported = now;
            let [x, y, z] = odom.pose.position;
            say!("{now:8.1} s  x {x:6.2}  y {y:6.2}  z {z:5.2}");
            if landing && z < 0.15 {
                say!("{now:8.1} s  Landed");
                return Ok(());
            }
        }
        // The robot's own map, such as from slam_toolbox. Positions here are
        // the robot's own, so the map lies where it says. Without its place
        // on the map, the brain counts from where odometry starts instead.
        if let Some(grid) = robot.robot_map() {
            if !told_map {
                let (w, h) = (grid.info.width, grid.info.height);
                say!("The robot's map arrived: {w} x {h} cells");
                told_map = true;
            }
            if cfg.topics.pose.is_empty() {
                if !told_no_pose {
                    say!("The robot's map is not used: set its 'pose' topic too");
                    told_no_pose = true;
                }
            } else {
                match GridMap::from_grid(&grid, Isometry2::identity()) {
                    Ok(map) => brain.set_map(map),
                    Err(e) => say!("The robot's map was not used: {e:#}"),
                }
            }
        }
        brain.sense(&sensors, now);
        if let Some(goal) = robot.goal() {
            say!("New goal: {:?}", goal.pose.position);
            brain.set_goal(goal.pose);
        }
        if tick.is_multiple_of(1000) && tick > 0 {
            save(&*brain);
        }
        // Sense at 100 Hz, think at 20 Hz.
        if tick.is_multiple_of(5) {
            if let Some(cmd) = brain.think(now) {
                robot.send(&cmd)?;
            }
            if state != Some(brain.state()) {
                state = Some(brain.state());
                let why = brain.reason().unwrap_or_default();
                say!("{now:8.1} s  {:?} {why}", brain.state());
                let reached = brain.state() == State::Reached;
                if reached && let Some(at) = reach.take() {
                    say!("{now:8.1} s  Moving the arm's tool to {at:?}");
                    brain.set_line(tool_down(at));
                } else if args.once && reached && !landing {
                    save(&*brain);
                    landing = matches!(cfg.kind, RobotKind::Drone(_)) && robot.can_land();
                    if !landing {
                        return Ok(());
                    }
                    robot.land()?;
                    brain.cancel();
                }
            }
            if status != robot.status() {
                status = robot.status();
                say!("{now:8.1} s  {}", status.as_deref().unwrap_or("All clear"));
            }
        }
        next += Duration::from_millis(10);
        std::thread::sleep(next.saturating_duration_since(Instant::now()));
    }
    Ok(())
}

/// A place given as x,y or x,y,z in metres, by the option `name`.
fn point(values: &[f64], name: &str) -> anyhow::Result<Option<[f64; 3]>> {
    Ok(match *values {
        [] => None,
        [x, y] => Some([x, y, 0.0]),
        [x, y, z] => Some([x, y, z]),
        _ => anyhow::bail!("{name} needs two or three numbers"),
    })
}

/// A goal for an arm's tool, which then points straight down.
fn tool_down(at: [f64; 3]) -> Pose {
    let mut goal = Pose::at(at);
    goal.orientation = [0.0, 1.0, 0.0, 0.0];
    goal
}
