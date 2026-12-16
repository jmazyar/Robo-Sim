//! The brain on its own, for a robot's onboard computer.

use clap::Parser;
use robo_brain::make_brain;
use robo_link::{Address, ToRobot};
use robo_msgs::{Pose, RobotConfig};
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
    /// Fraction of the robot's speed limits to use. Start low on real hardware.
    #[arg(long, default_value_t = 1.0)]
    speed: f64,
    /// Address of the robot or its Zenoh bridge, such as tcp/192.168.1.20:7447
    #[arg(long)]
    connect: Option<String>,
    /// Wait for the robot on this address instead, such as tcp/0.0.0.0:7447
    #[arg(long)]
    listen: Option<String>,
    /// Put before every topic name, to tell several robots apart
    #[arg(long, default_value = "")]
    namespace: String,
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
    let robot = ToRobot::connect(
        &cfg,
        &Address {
            connect: args.connect,
            listen: args.listen,
            namespace: args.namespace,
        },
    )?;
    match args.goal[..] {
        [] => {}
        [x, y] => brain.set_goal(Pose::at([x, y, 0.0])),
        [x, y, z] => brain.set_goal(Pose::at([x, y, z])),
        _ => anyhow::bail!("--goal needs two or three numbers"),
    }
    println!("{}: waiting for sensor data", cfg.name);

    let start = Instant::now();
    let mut state = None;
    let mut next = start;
    for tick in 0u64.. {
        let now = start.elapsed().as_secs_f64();
        brain.sense(&robot.sensors(), now);
        if let Some(goal) = robot.goal() {
            println!("New goal: {:?}", goal.pose.position);
            brain.set_goal(goal.pose);
        }
        // Sense at 100 Hz, think at 20 Hz.
        if tick.is_multiple_of(5) {
            if let Some(cmd) = brain.think(now) {
                robot.send(&cmd)?;
            }
            if state != Some(brain.state()) {
                state = Some(brain.state());
                println!("{now:8.1} s  {:?}", brain.state());
            }
        }
        next += Duration::from_millis(10);
        std::thread::sleep(next.saturating_duration_since(Instant::now()));
    }
    Ok(())
}
