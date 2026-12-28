//! Checks robot packages, for contributors and for the automatic checks.

use anyhow::{Context, bail, ensure};
use clap::{Parser, Subcommand};
use robo_brain::{State, kinematics::Chain};
use robo_models::export::{self, Format};
use robo_models::import::world;
use robo_models::library::{self, Kind};
use robo_msgs::{Arm, Pose, RobotConfig, RobotKind, say};
use robo_sim::{Runner, Scene};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

#[derive(Parser)]
#[command(about = "Checks, downloads, imports and exports robots and scenes.")]
struct Args {
    #[command(subcommand)]
    what: What,
}

#[derive(Subcommand)]
enum What {
    /// Load robot files and let each robot do a test mission
    Check {
        #[arg(required = true)]
        robots: Vec<PathBuf>,
    },
    /// List the robots of the library
    List,
    /// Download robots of the library, check them, and keep them in a folder
    Install {
        /// Names from `list`, or nothing for all
        ids: Vec<String>,
        #[arg(long)]
        to: PathBuf,
    },
    /// Make a robot from a URDF, xacro or MJCF file
    Import {
        file: PathBuf,
        #[arg(long = "as")]
        kind: Kind,
        #[arg(long)]
        to: PathBuf,
    },
    /// Make a scene from a Gazebo world or a MuJoCo file
    ImportScene {
        file: PathBuf,
        #[arg(long)]
        to: PathBuf,
    },
    /// Write a robot and a scene for another simulator
    Export {
        robot: PathBuf,
        scene: PathBuf,
        #[arg(long = "for")]
        format: Format,
        /// A new folder
        #[arg(long)]
        to: PathBuf,
    },
    /// List the files a catalog entry needs, from a clone of its repository
    Pin { entry: PathBuf, clone: PathBuf },
    /// Show what is in a URDF, xacro or MJCF file
    Inspect { file: PathBuf },
}

fn main() -> anyhow::Result<ExitCode> {
    let mut failed = 0;
    let mut report = |name: &str, result: anyhow::Result<String>| match result {
        Ok(text) => say!("ok      {name}: {text}"),
        Err(e) => {
            failed += 1;
            say!("FAILED  {name}: {e:#}");
        }
    };
    match Args::parse().what {
        What::Check { robots } => {
            for r in robots {
                report(&r.display().to_string(), check(&r));
            }
        }
        What::List => {
            for e in library::catalog()? {
                say!("{:24} {} {}", e.id, e.robot.maker, e.robot.name);
            }
        }
        What::Install { ids, to } => {
            let catalog = library::catalog()?;
            if let Some(id) = ids.iter().find(|id| catalog.iter().all(|e| e.id != **id)) {
                bail!("the library has no robot '{id}'");
            }
            for e in catalog
                .iter()
                .filter(|e| ids.is_empty() || ids.iter().any(|i| i == e.id))
            {
                let result = library::install(e, &to, |_| {}).and_then(|(file, warnings)| {
                    warnings.iter().for_each(|w| say!("        {w}"));
                    check(&file)
                });
                report(e.id, result);
            }
        }
        What::Import { file, kind, to } => {
            let (robot, warnings) = library::import(&file, kind, &to)?;
            warnings.iter().for_each(|w| say!("        {w}"));
            report(&robot.display().to_string(), check(&robot));
        }
        What::ImportScene { file, to } => {
            let (scene, warnings) = world::import(&file, &to)?;
            warnings.iter().for_each(|w| say!("        {w}"));
            say!("ok      {}", scene.display());
        }
        What::Export {
            robot,
            scene,
            format,
            to,
        } => {
            // The scene's other robots are in the robots folder beside its
            // own folder, as in the data folder.
            let folder = scene.parent().and_then(Path::parent);
            let data = folder.unwrap_or(Path::new("."));
            let (robot, scene) = (RobotConfig::load(robot)?, Scene::load(&scene)?);
            let others = export::scene_robots(&scene, &data.join("robots"))?;
            let warnings = export::export_with(&robot, &scene, &others, format, &to)?;
            warnings.iter().for_each(|w| say!("        {w}"));
            say!("ok      {}", to.display());
        }
        What::Pin { entry, clone } => {
            let text = std::fs::read_to_string(&entry)?;
            let robot = RobotConfig::parse(&text)?;
            let source = robot.source.context("the entry has no [source]")?;
            let files = library::needed_files(&source, &clone)?;
            let list: String = files.iter().map(|f| format!("  {f:?},\n")).collect();
            // Replaces an older list.
            let (before, after) = match text.split_once("files = [") {
                Some((before, rest)) => (before, rest.split_once("]\n").map_or("", |r| r.1)),
                None => {
                    let end = text.find("[source]").context("no [source]")? + "[source]\n".len();
                    (&text[..end], &text[end..])
                }
            };
            std::fs::write(&entry, format!("{before}files = [\n{list}]\n{after}"))?;
            say!("{}: {} files", entry.display(), files.len());
        }
        What::Inspect { file } => inspect(&file)?,
    }
    Ok(if failed == 0 {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    })
}

fn inspect(file: &Path) -> anyhow::Result<()> {
    let root = file.ancestors().nth(3).unwrap_or(Path::new("."));
    let (model, warnings) = robo_models::read(file, root, None)?;
    let (low, high) = model.bounds()?;
    say!(
        "{}: {:.2} kg, from {low:.3?} to {high:.3?}",
        model.name,
        model.mass()
    );
    for j in &model.joints {
        say!(
            "  {:?} {} ({} -> {}) {:.2}..{:.2} axis {:.0?}",
            j.kind,
            j.name,
            j.parent,
            j.child,
            j.min,
            j.max,
            j.axis.as_slice()
        );
    }
    say!("tips: {}", model.tips().join(", "));
    warnings.iter().for_each(|w| say!("{w}"));
    Ok(())
}

fn check(file: &Path) -> anyhow::Result<String> {
    let robot = RobotConfig::load(file)?;
    check_on(&robot)?;
    if let Some(arm) = robot.carried_arm() {
        check_mount(&robot, arm)?;
        check_home(&Chain::of(arm)?, &arm.home)?;
    }
    let speed = match &robot.kind {
        RobotKind::Arm(a) => {
            return check_arm(&robot, &Chain::of(a)?, &a.home);
        }
        RobotKind::Mobile(m) => m.max_speed,
        RobotKind::Legged(l) => l.max_speed,
        RobotKind::Drone(d) => d.max_speed,
    };
    // Around a wall, with and without people knowing about it in advance.
    let scene = Scene::parse(
        "name = \"Check\"\nfloor = [20.0, 20.0]\nstart = [-4.0, 0.0, 0.0]\n\
         [[box]]\npos = [0.0, 0.0, 1.5]\nsize = [0.4, 3.0, 3.0]\n",
    )?;
    let goal = [4.0, 0.5, 0.0];
    let mut run = Runner::new(&robot, &scene)?;
    drawn(&run)?;
    let (state, hit) = run.run_to(Pose::at(goal), 60.0 + 30.0 / speed)?;
    let at = run.sim.truth().pose.position;
    ensure!(!hit, "it touched the wall");
    ensure!(state == State::Reached, "it ended as {state:?} at {at:.2?}");
    let off = (at[0] - goal[0]).hypot(at[1] - goal[1]);
    ensure!(off < 0.35, "it stopped {off:.2} m from the goal");
    Ok(format!(
        "around a wall in {:.0} s, {:.0} cm off",
        run.sim.time(),
        off * 100.0
    ))
}

/// The 3D view has to be able to show it.
fn drawn(run: &Runner) -> anyhow::Result<()> {
    let (shapes, poses) = (run.sim.visuals(), run.sim.poses());
    ensure!(!shapes.is_empty(), "there is nothing to see");
    ensure!(
        shapes.len() == poses.len(),
        "{} shapes have {} positions",
        shapes.len(),
        poses.len()
    );
    Ok(())
}

/// Every sensor that is `on` a link of the robot's arm names one of its links.
fn check_on(robot: &RobotConfig) -> anyhow::Result<()> {
    let mut on: Vec<(&str, &str)> = Vec::new();
    for c in robot.cameras().iter().chain(robot.thermals()) {
        on.extend(c.on.as_deref().map(|link| (c.name.as_str(), link)));
    }
    for l in robot.lidars() {
        on.extend(l.on.as_deref().map(|link| (l.name.as_str(), link)));
    }
    for l in robot.lidars_3d() {
        on.extend(l.on.as_deref().map(|link| (l.name.as_str(), link)));
    }
    for r in robot.ranges() {
        on.extend(r.on.as_deref().map(|link| (r.name.as_str(), link)));
    }
    let Some(arm) = robot.arm() else {
        if let Some((name, link)) = on.first() {
            bail!("the sensor '{name}' is on '{link}', but there is no arm");
        }
        return Ok(());
    };
    let urdf = urdf_rs::read_file(&arm.urdf)
        .with_context(|| format!("cannot read URDF file {}", arm.urdf.display()))?;
    let links: Vec<&str> = urdf.links.iter().map(|l| l.name.as_str()).collect();
    for (name, link) in on {
        ensure!(
            link == "tool" || links.contains(&link),
            "the sensor '{name}' is on '{link}', which is not a link of the arm. Its links: \
             tool, {}",
            links.join(", ")
        );
    }
    Ok(())
}

/// The base of the arm that a robot carries sits on the robot.
fn check_mount(robot: &RobotConfig, arm: &Arm) -> anyhow::Result<()> {
    let size = match &robot.kind {
        RobotKind::Mobile(m) => m.size,
        RobotKind::Legged(l) => l.size,
        RobotKind::Arm(_) | RobotKind::Drone(_) => return Ok(()),
    };
    let [x, y, z] = arm.mount;
    ensure!(
        [x, y, z, arm.mount_yaw].iter().all(|v| v.is_finite()),
        "the arm's mount is not a number"
    );
    let on = x.abs() <= size[0] && y.abs() <= size[1] && (0.0..=2.0 * size[2]).contains(&z);
    ensure!(
        on,
        "the arm's mount, {:?}, is not on the robot, whose size is {size:?}: mount is x ahead, \
         y left and z up from the floor below the robot's centre",
        arm.mount
    );
    Ok(())
}

/// The arm starts within the limits of its joints.
fn check_home(chain: &Chain, home: &[f64]) -> anyhow::Result<()> {
    ensure!(
        home.len() == chain.limits.len(),
        "'home' has {} values, but the arm has {} joints",
        home.len(),
        chain.limits.len()
    );
    for (l, q) in chain.limits.iter().zip(home) {
        ensure!(
            (l.min..=l.max).contains(q),
            "the home position of {} is outside {:.2} to {:.2}",
            l.name,
            l.min,
            l.max
        );
    }
    Ok(())
}

fn check_arm(robot: &RobotConfig, chain: &Chain, home: &[f64]) -> anyhow::Result<String> {
    check_home(chain, home)?;
    let scene = Scene::parse("name = \"Check\"\nfloor = [10.0, 10.0]\n")?;
    let mut run = Runner::new(robot, &scene)?;
    drawn(&run)?;
    let mut seed = 3u64;
    let mut random = || {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (seed >> 33) as f64 / (1u64 << 30) as f64 - 1.0
    };
    // The app lets the tool point straight down.
    let down = (0..30).filter(|_| {
        let reach = chain.reach() * (0.5 + 0.3 * random());
        let (sin, cos) = random().sin_cos();
        let height = chain.reach() * (0.15 + 0.1 * random());
        let target = Pose {
            orientation: [0.0, 1.0, 0.0, 0.0],
            ..Pose::at([reach * cos, reach * sin, height])
        };
        chain.solve(&target, home, |_| true).is_some()
    });
    let down = down.count();
    ensure!(
        down > 2,
        "the tool can hardly point down. Does its z axis point out of it?"
    );
    let (mut reached, mut worst, mut problem) = (0, 0f64, String::new());
    // Some of the poses are impossible, because the arm would touch itself.
    for _ in 0..30 {
        if reached == 8 {
            break;
        }
        let q: Vec<f64> = (chain.limits.iter().zip(home))
            .map(|(l, h)| (h + 0.7 * random()).clamp(l.min, l.max))
            .collect();
        let goal = chain.tool(&q);
        let target = Pose {
            position: goal.translation.vector.into(),
            orientation: goal.rotation.coords.into(),
        };
        let (state, hit) = run.run_to(target, 60.0)?;
        ensure!(!hit, "it touched something");
        if state != State::Reached {
            let brain = &run.lead.brain;
            problem = brain.reason().unwrap_or("it did not arrive").to_owned();
            continue;
        }
        let joints = loop {
            if let Some(s) = run.step()? {
                break s.joints.context("the arm reports no joints")?;
            }
        };
        let q: Option<Vec<f64>> = (chain.limits.iter())
            .map(|l| Some(joints.position[joints.name.iter().position(|n| *n == l.name)?]))
            .collect();
        let tool = chain.tool(&q.context("the arm does not report all joints")?);
        worst = worst.max((tool.translation.vector - goal.translation.vector).norm());
        reached += 1;
    }
    ensure!(
        reached >= 5,
        "it reached only {reached} of 30 poses near its home position. {problem}"
    );
    ensure!(worst < 0.005, "the tool was {:.1} mm off", worst * 1000.0);
    Ok(format!(
        "{reached} poses, at most {:.2} mm off, {down} of 30 places from above",
        worst * 1000.0
    ))
}
