//! Runs the simulator for another program, such as a Python script.

use clap::Parser;
use std::path::PathBuf;

/// Reads requests as JSON lines and answers each with the robot's state.
///
/// python/robosim.py starts this program by itself.
#[derive(Parser)]
struct Args {
    /// Folder with robots/ and scenes/
    #[arg(long, default_value = ".")]
    data: PathBuf,
}

fn main() -> anyhow::Result<()> {
    let args = Args::parse();
    robo_models::serve::serve(
        &args.data,
        std::io::stdin().lock(),
        std::io::stdout().lock(),
    )
}
