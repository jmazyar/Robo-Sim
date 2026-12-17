//! Lets another program run the simulator: one JSON object per line in, one
//! per line out. `python/robosim.py` is made for this.

use crate::library;
use anyhow::{Context, bail, ensure};
use robo_brain::State;
use robo_brain::kinematics::Chain;
use robo_msgs::{
    Command, JointTrajectory, JointTrajectoryPoint, Pose, RobotConfig, RobotKind, Sensors, Time,
    Twist,
};
use robo_sim::{Faults, Runner, STEPS_PER_SECOND, Scene};
use serde::Deserialize;
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::io::{BufRead, Write};
use std::path::{Path, PathBuf};

#[derive(Deserialize)]
#[serde(tag = "do", rename_all = "snake_case", deny_unknown_fields)]
enum Request {
    /// Starts a simulation, instead of the one that runs.
    Start {
        /// A file, a name in the data folder, or a name from the library.
        robot: String,
        /// A file, a name in the data folder, or the text of a scene file.
        scene: String,
        #[serde(default = "one")]
        seed: u64,
        #[serde(default)]
        faults: Faults,
    },
    Step {
        seconds: f64,
    },
    /// Where to go, or where to move an arm's tool.
    Go {
        to: [f64; 3],
        /// The heading, or none for any.
        heading: Option<f64>,
        /// An arm's tool points straight down.
        #[serde(default)]
        down: bool,
    },
    /// Steers the robot without its brain, until `go` or `stop`.
    Drive {
        linear: [f64; 3],
        turn: f64,
    },
    Joints {
        positions: BTreeMap<String, f64>,
        seconds: f64,
    },
    /// Closes an arm's gripper, or opens it.
    Grip {
        close: bool,
    },
    Stop,
    Faults {
        faults: Faults,
    },
}

fn one() -> u64 {
    1
}

struct Running {
    runner: Runner,
    robot: RobotConfig,
    chain: Option<Chain>,
    seen: Sensors,
    touched: bool,
}

/// Serves requests until the input ends.
pub fn serve(data: &Path, input: impl BufRead, mut output: impl Write) -> anyhow::Result<()> {
    let mut running = None;
    for line in input.lines() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        let reply = match answer(&line, data, &mut running) {
            Ok(state) => json!({"ok": true, "state": state}),
            Err(e) => json!({"ok": false, "error": format!("{e:#}")}),
        };
        writeln!(output, "{reply}")?;
        output.flush()?;
    }
    Ok(())
}

fn answer(line: &str, data: &Path, running: &mut Option<Running>) -> anyhow::Result<Value> {
    let request = serde_json::from_str(line).context("not a valid request")?;
    if let Request::Start {
        robot,
        scene,
        seed,
        faults,
    } = request
    {
        *running = Some(Running::start(data, &robot, &scene, seed, faults)?);
    } else {
        let run = running.as_mut().context("nothing was started")?;
        run.answer(request)?;
    }
    running.as_ref().map(Running::state).context("not started")
}

impl Running {
    fn start(
        data: &Path,
        robot: &str,
        scene: &str,
        seed: u64,
        faults: Faults,
    ) -> anyhow::Result<Self> {
        faults.check()?;
        let robot = RobotConfig::load(find_robot(data, robot)?)?;
        let scene =
            if scene.contains('\n') {
                Scene::parse(scene).context("in the scene")?
            } else {
                Scene::load(find(&data.join("scenes"), scene).with_context(|| {
                    format!("there is no scene '{scene}' in {}", data.display())
                })?)?
            };
        let chain = match &robot.kind {
            RobotKind::Arm(a) => Some(Chain::of(a)?),
            _ => None,
        };
        let mut runner = Runner::new(&robot, &scene)?;
        runner.sim.set_seed(seed);
        runner.sim.set_faults(faults);
        let mut run = Self {
            runner,
            robot,
            chain,
            seen: Sensors::default(),
            touched: false,
        };
        // Until every sensor has reported once.
        run.step(0.1 + faults.delay)?;
        Ok(run)
    }

    fn step(&mut self, seconds: f64) -> anyhow::Result<()> {
        self.touched = false;
        let steps = (seconds * f64::from(STEPS_PER_SECOND)).round().max(1.0) as u64;
        for _ in 0..steps {
            if let Some(new) = self.runner.step()? {
                self.seen.update(new);
            }
            self.touched |= self.runner.sim.robot_touches_obstacle();
        }
        Ok(())
    }

    fn answer(&mut self, request: Request) -> anyhow::Result<()> {
        match request {
            Request::Start { .. } => unreachable!("handled before"),
            Request::Step { seconds } => {
                ensure!(
                    (0.0..=3600.0).contains(&seconds),
                    "seconds must be between 0 and 3600"
                );
                self.step(seconds)?;
            }
            Request::Go { to, heading, down } => {
                ensure!(to.iter().all(|v| v.is_finite()), "the goal is not a number");
                let mut goal = Pose::at(to);
                if down {
                    goal.orientation = [0.0, 1.0, 0.0, 0.0];
                } else if let Some(h) = heading {
                    goal.orientation = [0.0, 0.0, (h / 2.0).sin(), (h / 2.0).cos()];
                }
                self.runner.manual = None;
                self.runner.brain.set_goal(goal);
            }
            Request::Drive { linear, turn } => {
                ensure!(self.chain.is_none(), "arms cannot drive");
                ensure!(
                    linear.iter().chain([&turn]).all(|v| v.is_finite()),
                    "the speed is not a number"
                );
                self.runner.brain.cancel();
                self.runner.manual = Some(Twist {
                    linear,
                    angular: [0.0, 0.0, turn],
                });
            }
            Request::Joints { positions, seconds } => self.move_joints(positions, seconds)?,
            Request::Grip { close } => {
                ensure!(self.chain.is_some(), "only arms have a gripper");
                self.runner.brain.grip(close);
            }
            Request::Stop => {
                self.runner.manual = None;
                self.runner.brain.cancel();
            }
            Request::Faults { faults } => {
                faults.check()?;
                self.runner.sim.set_faults(faults);
            }
        }
        Ok(())
    }

    fn move_joints(&mut self, to: BTreeMap<String, f64>, seconds: f64) -> anyhow::Result<()> {
        let chain = self.chain.as_ref().context("this robot is not an arm")?;
        ensure!(!to.is_empty(), "no joints given");
        ensure!(
            (0.01..=3600.0).contains(&seconds),
            "seconds must be between 0.01 and 3600"
        );
        for (name, q) in &to {
            let Some(limit) = chain.limits.iter().find(|l| l.name == *name) else {
                let names: Vec<_> = chain.limits.iter().map(|l| l.name.as_str()).collect();
                bail!("there is no joint '{name}', only {}", names.join(", "));
            };
            ensure!(
                (limit.min..=limit.max).contains(q),
                "{name} must be between {:.3} and {:.3} rad",
                limit.min,
                limit.max
            );
        }
        if self.runner.brain.state() == State::Moving {
            // Its own command to stop would come after this one.
            self.runner.brain.cancel();
            self.step(0.05)?;
        }
        let (joint_names, positions) = to.into_iter().unzip();
        self.runner
            .sim
            .command(&Command::Trajectory(JointTrajectory {
                joint_names,
                points: vec![JointTrajectoryPoint {
                    positions,
                    time_from_start: Time::from_secs(seconds),
                    ..Default::default()
                }],
                ..Default::default()
            }))
    }

    fn state(&self) -> Value {
        let truth = self.runner.sim.truth();
        let round = |v: f64| (v * 1e6).round() / 1e6;
        let odom = self.seen.odom.as_ref().map(|o| {
            json!({
                "position": o.pose.position.map(round),
                "heading": round(o.pose.yaw()),
                "linear": o.twist.linear.map(round),
                "turn": round(o.twist.angular[2]),
            })
        });
        let scan = self.seen.scan.as_ref().map(|s| {
            // JSON knows neither infinity nor NaN.
            let ranges: Vec<Value> = (s.ranges.iter())
                .map(|r| match r {
                    r if r.is_nan() => Value::Null,
                    r if r.is_infinite() => json!(-1),
                    r => json!((f64::from(*r) * 1e4).round() / 1e4),
                })
                .collect();
            json!({
                "time": s.header.stamp.secs(),
                "start": s.angle_min,
                "step": s.angle_increment,
                "ranges": ranges,
            })
        });
        let joints = self.seen.joints.as_ref().map(|j| {
            let all = j.name.iter().zip(&j.position);
            all.map(|(n, q)| (n.clone(), round(*q)))
                .collect::<BTreeMap<_, _>>()
        });
        let tool = (self.chain.as_ref().zip(self.seen.joints.as_ref())).and_then(|(chain, j)| {
            let q: Option<Vec<f64>> = (chain.limits.iter())
                .map(|l| Some(j.position[j.name.iter().position(|n| *n == l.name)?]))
                .collect();
            let at: [f64; 3] = chain.tool(&q?).translation.vector.into();
            Some(at.map(round))
        });
        let estimate = (self.runner.brain.pose())
            .map(|p| json!({"position": p.position.map(round), "heading": round(p.yaw())}));
        json!({
            "robot": self.robot.name,
            "time": self.runner.sim.time(),
            "status": match self.runner.brain.state() {
                _ if self.runner.manual.is_some() => "driving",
                State::Idle => "idle",
                State::Moving => "moving",
                State::Reached => "reached",
                State::Blocked => "blocked",
                State::NoSensors => "no sensors",
                State::Locating => "locating",
            },
            "reason": self.runner.brain.reason(),
            "position": truth.pose.position.map(round),
            "heading": round(truth.pose.yaw()),
            "estimate": estimate,
            "odom": odom,
            "scan": scan,
            "joints": joints,
            "tool": tool,
            "touching": self.touched,
        })
    }
}

/// A file, or a name in this folder.
fn find(folder: &Path, name: &str) -> Option<PathBuf> {
    let file = Path::new(name);
    if file.is_file() {
        return Some(file.to_owned());
    }
    [
        folder.join(format!("{name}.toml")),
        folder.join(name).join("robot.toml"),
    ]
    .into_iter()
    .find(|f| f.is_file())
}

/// Downloads the robot if it is in the library and not here yet.
fn find_robot(data: &Path, name: &str) -> anyhow::Result<PathBuf> {
    let folder = data.join("robots");
    if let Some(file) = find(&folder, name) {
        return Ok(file);
    }
    let catalog = library::catalog()?;
    let entry = catalog.iter().find(|e| e.id == name).with_context(|| {
        format!(
            "there is no robot '{name}' in {} or in the library",
            folder.display()
        )
    })?;
    std::fs::create_dir_all(&folder)?;
    eprintln!("Downloading {name}");
    let (file, _) = library::install(entry, &folder, |_| {})?;
    Ok(file)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn talk(requests: &str) -> Vec<Value> {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let mut out = Vec::new();
        serve(Path::new(root), requests.as_bytes(), &mut out).unwrap();
        (String::from_utf8(out).unwrap().lines())
            .map(|l| serde_json::from_str(l).unwrap())
            .collect()
    }

    #[test]
    fn drives_and_navigates() {
        let replies = talk(
            r#"{"do":"start","robot":"amr","scene":"empty"}
            {"do":"drive","linear":[0.5,0,0],"turn":0}
            {"do":"step","seconds":3}
            {"do":"go","to":[0,0,0]}
            {"do":"step","seconds":12}"#,
        );
        assert!(replies.iter().all(|r| r["ok"] == true), "{replies:?}");
        let x = |i: usize| replies[i]["state"]["position"][0].as_f64().unwrap();
        assert!(x(2) > 1.0, "{}", x(2));
        assert!(x(4).abs() < 0.15, "{}", x(4));
        assert_eq!(replies[4]["state"]["status"], "reached");
        let rays = replies[4]["state"]["scan"]["ranges"].as_array().unwrap();
        assert_eq!(rays.len(), 360);
    }

    #[test]
    fn moves_joints() {
        let replies = talk(
            r#"{"do":"start","robot":"arm6","scene":"name = \"Text\"\nfloor = [5.0, 5.0]\n"}
            {"do":"joints","positions":{"joint_1":0.5},"seconds":1}
            {"do":"step","seconds":1.5}
            {"do":"joints","positions":{"joint_1":50},"seconds":1}
            {"do":"drive","linear":[1,0,0],"turn":0}"#,
        );
        let q = &replies[2]["state"]["joints"]["joint_1"];
        assert!((q.as_f64().unwrap() - 0.5).abs() < 0.01, "{q}");
        assert!(replies[3]["error"].as_str().unwrap().contains("between"));
        assert_eq!(replies[4]["ok"], false);
    }

    #[test]
    fn mistakes_are_answered() {
        let replies = talk(
            "nonsense\n{\"do\":\"step\",\"seconds\":1}\n{\"do\":\"start\",\"robot\":\"nobody\",\"scene\":\"empty\"}\n",
        );
        assert_eq!(replies.len(), 3);
        assert!(replies.iter().all(|r| r["ok"] == false));
    }
}
