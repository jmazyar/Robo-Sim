//! Runs one mission without a window, as fast as the computer allows.

use clap::Parser;
use robo_brain::State;
use robo_msgs::{Pose, RobotConfig};
use robo_sim::{Runner, Scene};
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Instant;

/// Simulates one mission and reports how it went.
///
/// Exits with 0 if the robot reached the goal without touching anything.
#[derive(Parser)]
struct Args {
    /// The robot file, such as robots/amr.toml
    robot: PathBuf,
    /// The scene file, such as scenes/warehouse.toml
    scene: PathBuf,
    /// Where to go: x,y or x,y,z in metres
    #[arg(
        long,
        value_delimiter = ',',
        allow_negative_numbers = true,
        required = true,
        num_args = 1
    )]
    goal: Vec<f64>,
    /// Give up after this many simulated seconds
    #[arg(long, default_value_t = 120.0)]
    timeout: f64,
}

fn main() -> anyhow::Result<ExitCode> {
    let args = Args::parse();
    let goal = match args.goal[..] {
        [x, y] => [x, y, 0.0],
        [x, y, z] => [x, y, z],
        _ => anyhow::bail!("--goal needs two or three numbers"),
    };
    let cfg = RobotConfig::load(&args.robot)?;
    let mut run = Runner::new(&cfg, &Scene::load(&args.scene)?)?;
    let clock = Instant::now();
    let (state, hit) = run.run_to(Pose::at(goal), args.timeout)?;
    let (took, t) = (clock.elapsed().as_secs_f64(), run.sim.time());
    let [x, y, z] = run.sim.truth().pose.position;
    println!(
        "{}: {state:?} after {t:.1} s, at {x:.2}, {y:.2}, {z:.2}",
        cfg.name
    );
    println!("Touched an obstacle: {}", if hit { "yes" } else { "no" });
    println!("Simulated in {took:.2} s, {:.0} times real time", t / took);
    Ok(if state == State::Reached && !hit {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    })
}
