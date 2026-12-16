//! The simulator without a window, posing as a robot on the network.

use clap::Parser;
use robo_link::{Address, ToBrain};
use robo_msgs::RobotConfig;
use robo_sim::{STEPS_PER_SECOND, Scene, Simulation};
use std::path::PathBuf;
use std::time::{Duration, Instant};

/// Simulates a robot in real time and talks to a brain over the network.
#[derive(Parser)]
struct Args {
    /// The robot file, such as robots/amr.toml
    robot: PathBuf,
    /// The scene file, such as scenes/warehouse.toml
    scene: PathBuf,
    /// Address to connect to, such as tcp/192.168.1.20:7447
    #[arg(long)]
    connect: Option<String>,
    /// Address to wait on, such as tcp/0.0.0.0:7447
    #[arg(long)]
    listen: Option<String>,
    /// Put before every topic name, to tell several robots apart
    #[arg(long, default_value = "")]
    namespace: String,
}

fn main() -> anyhow::Result<()> {
    let args = Args::parse();
    let cfg = RobotConfig::load(&args.robot)?;
    let mut sim = Simulation::new(&cfg, &Scene::load(&args.scene)?)?;
    let brain = ToBrain::connect(
        &cfg,
        &Address {
            connect: args.connect,
            listen: args.listen,
            namespace: args.namespace,
        },
    )?;
    println!("{}: simulating", cfg.name);

    let start = Instant::now();
    let mut reported = 0.0;
    loop {
        if let Some(cmd) = brain.command()
            && let Err(e) = sim.command(&cmd)
        {
            eprintln!("Ignored a command: {e}");
        }
        if let Some(sensors) = sim.step() {
            brain.send(&sensors)?;
        }
        if sim.time() - reported >= 2.0 {
            reported = sim.time();
            let [x, y, z] = sim.truth().pose.position;
            println!("{reported:8.1} s  x {x:6.2}  y {y:6.2}  z {z:5.2}");
        }
        let due = Duration::from_secs_f64(sim.time());
        // Sleeping for every step is too coarse; catch up a few at a time.
        if let Some(wait) = due.checked_sub(start.elapsed())
            && wait > Duration::from_millis(1000 / STEPS_PER_SECOND as u64)
        {
            std::thread::sleep(wait);
        }
    }
}
