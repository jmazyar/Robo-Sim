//! Runs test suites and reports how often the robot succeeds.

use clap::Parser;
use robo_msgs::say;
use robo_sim::suite::{Compare, Suite};
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::AtomicU64;
use std::time::Instant;

/// Repeats missions with other starts, obstacles and sensor errors.
///
/// Exits with 0 if enough runs of every suite succeeded.
#[derive(Parser)]
struct Args {
    /// Suite files, such as suites/warehouse.toml
    #[arg(required = true)]
    suites: Vec<PathBuf>,
    /// How many runs, instead of the number in the file
    #[arg(long)]
    runs: Option<u64>,
    /// The seed of the first run. To repeat one run, add --runs 1
    #[arg(long, default_value_t = 1)]
    seed: u64,
    /// Write all results to this file
    #[arg(long)]
    json: Option<PathBuf>,
}

fn main() -> anyhow::Result<ExitCode> {
    let args = Args::parse();
    let workers = std::thread::available_parallelism().map_or(1, usize::from);
    let mut reports = Vec::new();
    for file in &args.suites {
        let mut suite = Suite::load(file)?;
        if let Some(runs) = args.runs {
            anyhow::ensure!(runs > 0, "--runs must be at least 1");
            suite.runs = runs;
        }
        let clock = Instant::now();
        let mut r = suite.run_all(args.seed, workers, &AtomicU64::new(0))?;
        let simulated: f64 = r.runs.iter().map(|r| r.time).sum();
        say!("{}: {} runs", r.name, r.runs.len());
        say!(
            "  Success rate      {:.1} %, {:.1} % needed",
            100.0 * r.success_rate,
            100.0 * suite.pass.rate
        );
        if r.success_rate > 0.0 {
            say!(
                "  Time              {:.1} s on average, {:.1} s at most",
                r.average_time,
                r.longest_time
            );
            if r.average_distance > 0.01 {
                say!("  Way               {:.1} m on average", r.average_distance);
            }
            say!("  Error at a goal   {:.3} m at most", r.largest_error);
        }
        say!(
            "  Simulation speed  {:.0} times real time",
            simulated / clock.elapsed().as_secs_f64()
        );
        let failed: Vec<_> = r.runs.iter().filter(|r| !r.success).collect();
        for f in failed.iter().take(10) {
            let why = f.problem.as_deref().unwrap_or_default();
            say!("  Seed {} failed after {:.1} s: {why}", f.seed, f.time);
        }
        if failed.len() > 10 {
            say!("  and {} more", failed.len() - 10);
        }
        if let Some(f) = failed.first() {
            say!(
                "  Watch it: robo-sim --suite {} --seed {}",
                file.display(),
                f.seed
            );
        }
        say!("  {}", if r.passed { "PASSED" } else { "FAILED" });
        if let Some(compare) = Compare::load(file)? {
            // For comparison only: it does not decide whether the suite passed.
            r.compare = suite.compare(&compare, args.seed, workers, &AtomicU64::new(0))?;
            say!("  Compared, {} runs each:", suite.runs);
            for c in &r.compare {
                let o = &c.report;
                say!(
                    "    {:<26} {:5.1} % succeeded, {:5.1} s, {:5.1} m, {} bumps, lost {} times",
                    c.choice,
                    100.0 * o.success_rate,
                    o.average_time,
                    o.average_distance,
                    o.bumps,
                    o.lost
                );
            }
        }
        reports.push(r);
    }
    if let Some(path) = args.json {
        std::fs::write(path, serde_json::to_string_pretty(&reports)?)?;
    }
    Ok(if reports.iter().all(|r| r.passed) {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    })
}
