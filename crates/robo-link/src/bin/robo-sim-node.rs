//! The simulator without a window, posing as a robot on the network.

use clap::Parser;
use robo_link::{Address, ToBrain, act_as_robot};
use robo_msgs::{RobotConfig, say};
use robo_sim::{Scene, Simulation};
use std::path::PathBuf;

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
    say!("{}: simulating", cfg.name);

    let mut reported = 0.0;
    act_as_robot(&mut sim, &brain, None, |sim| {
        if sim.time() - reported >= 2.0 {
            reported = sim.time();
            let [x, y, z] = sim.truth().pose.position;
            say!("{reported:8.1} s  x {x:6.2}  y {y:6.2}  z {z:5.2}");
        }
        true
    })
}
