//! A recorded run written out as a dataset to learn from: a table of the
//! robot's poses, speeds and joints at every frame, and what its cameras and
//! laser scanners saw at every few frames, made again in the simulation.

use super::{Done, Frame, Runs, Tape, safe, stem};
use crate::Options;
use crate::session::Session;
use bevy_egui::egui;
use robo_msgs::{Camera, JointState, Lidar, Odometry, RobotConfig, RobotKind, Sensors};
use robo_sim::Scene;
use serde_json::json;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// Where datasets go, in the data folder.
const FOLDER: &str = "datasets";
/// The first and only episode of a dataset.
const EPISODE: &str = "episode_000000";
/// At most this many frames between two pictures.
const MOST_EVERY: usize = 100;

const EXPORT: &str = "Writes the run into a folder of datasets, to learn from: frames.csv with \
                      where the robot was, how fast it went and its joints at every frame, and \
                      pictures of its cameras and its laser scans at every few frames, made \
                      again in the simulation.";
const EVERY: &str = "A picture and a scan at every so many frames: a run has ten frames a \
                     second.";
const NOTE: &str = "Pictures and scans are made again in the simulation, with the robot where \
                    the run had it: people and things that move stand where the scene starts \
                    them, and other robots are left out.";

/// What a dataset is made from, on another thread.
struct Job {
    tape: Arc<Tape>,
    /// The robot that sees the pictures, and the scene. None: the run is
    /// of a robot that is not in this scene as it was, so only its table
    /// is written.
    seeing: Option<(RobotConfig, Scene)>,
    every: usize,
}

/// The export button and how often a picture is taken, under the chosen
/// run. Returns whether to export.
pub(super) fn button(ui: &mut egui::Ui, runs: &mut Runs) -> bool {
    let mut export = false;
    ui.horizontal(|ui| {
        let button = ui.button("Export as dataset…");
        export = button.on_hover_text(EXPORT).clicked();
        ui.label("a picture every").on_hover_text(EVERY);
        let every = egui::DragValue::new(&mut runs.export_every);
        ui.add(every.range(1..=MOST_EVERY));
        ui.label("frames");
    });
    export
}

/// Writes the chosen run as a dataset, into the data folder's datasets, on
/// another thread. It tells in the Runs tab when it is done.
pub(super) fn begin(runs: &mut Runs, session: &Session, options: &Options, data: &Path) {
    let Some(chosen) = &runs.chosen else {
        return;
    };
    let tape = chosen.tape.clone();
    let name = chosen.file.as_deref().map_or_else(|| "run".to_owned(), stem);
    // Only the same robot, with the same shapes, sees as it did then.
    let seeing = match (super::fits(&tape, session), options.scene()) {
        (Some(i), Ok(mut scene)) => {
            scene.randomize = None;
            Some((session.cfg_of(i).clone(), scene))
        }
        _ => None,
    };
    let job = Job {
        tape,
        seeing,
        every: runs.export_every.clamp(1, MOST_EVERY),
    };
    let folder = free(&data.join(FOLDER), &safe(&name));
    runs.message = "Writing the dataset…".to_owned();
    let send = runs.send.clone();
    std::thread::spawn(move || {
        let done = match write(&folder, &job) {
            Ok(()) => Done::Exported(folder),
            Err(e) => Done::Failed(format!("The dataset could not be written: {e:#}")),
        };
        let _ = send.send(done);
    });
}

/// `name` in `folder`, or with a number after it when there is one of that
/// name already.
fn free(folder: &Path, name: &str) -> PathBuf {
    let called = |n: usize| match n {
        1 => folder.join(name),
        n => folder.join(format!("{name} {n}")),
    };
    (1..10_000)
        .map(called)
        .find(|f| !f.exists())
        .unwrap_or_else(|| called(1))
}

/// Writes the dataset of `job` into `folder`.
fn write(folder: &Path, job: &Job) -> anyhow::Result<()> {
    let tape = &job.tape;
    let episode = folder.join(EPISODE);
    std::fs::create_dir_all(&episode)?;
    std::fs::write(episode.join("frames.csv"), table(tape))?;
    let mut cameras = Vec::new();
    let mut lidars = Vec::new();
    if let Some((cfg, scene)) = &job.seeing {
        (cameras, lidars) = sensors(cfg);
        see(&episode, job, cfg, scene, (&cameras, &lidars))?;
    }
    let cameras: Vec<_> = (cameras.iter())
        .map(|c| {
            json!({
                "name": c.name,
                "folder": format!("{EPISODE}/images/{}", safe(&c.name)),
                "width": c.size[0],
                "height": c.size[1],
                "fov_degrees": c.fov,
                "position": c.position,
            })
        })
        .collect();
    let lidars: Vec<_> = (lidars.iter())
        .map(|l| {
            json!({
                "name": l.name,
                "file": format!("{EPISODE}/scans/{}.csv", safe(&l.name)),
                "rays": l.rays,
                "fov_degrees": l.fov,
                "range_m": l.range,
                "position": l.position,
            })
        })
        .collect();
    let about = json!({
        "format": "robo-sim dataset 1",
        "robot": tape.robot,
        "scene": tape.scene,
        "recorded": tape.started,
        "real_robot": tape.real,
        "arm": tape.arm,
        "fps": 1.0 / tape.every,
        "picture_every_frames": job.every,
        "joints": tape.joints,
        "values": tape.names,
        "cameras": cameras,
        "lidars": lidars,
        "episodes": [{
            "index": 0,
            "folder": EPISODE,
            "frames": tape.frames.len(),
            "seconds": tape.length(),
            "events": tape.events,
        }],
        "note": NOTE,
    });
    let text = serde_json::to_string_pretty(&about)?;
    std::fs::write(folder.join("dataset.json"), text)?;
    Ok(())
}

/// The robot's connected cameras, or the one that the simulation makes up
/// without any, and its connected laser scanners.
fn sensors(cfg: &RobotConfig) -> (Vec<Camera>, Vec<Lidar>) {
    let connected = cfg.cameras().iter().filter(|c| c.connected);
    let mut cameras: Vec<Camera> = connected.cloned().collect();
    if cfg.cameras().is_empty() {
        let (mut camera, _) = cfg.camera();
        if camera.name.is_empty() {
            camera.name = "camera".to_owned();
        }
        cameras.push(camera);
    }
    let lidars = cfg.lidars().iter().filter(|l| l.connected);
    let lidars = lidars.cloned().collect();
    (cameras, lidars)
}

/// The pictures and scans of every `job.every`th frame, with the robot put
/// where the run had it.
fn see(
    episode: &Path,
    job: &Job,
    cfg: &RobotConfig,
    scene: &Scene,
    (cameras, lidars): (&[Camera], &[Lidar]),
) -> anyhow::Result<()> {
    let tape = &job.tape;
    let mut sim = robo_sim::Simulation::new(cfg, scene)?;
    let folders: Vec<PathBuf> = (cameras.iter())
        .map(|c| episode.join("images").join(safe(&c.name)))
        .collect();
    for folder in &folders {
        std::fs::create_dir_all(folder)?;
    }
    let mut scans: Vec<String> = (lidars.iter())
        .map(|l| {
            let rays: Vec<String> = (0..l.rays).map(|r| format!("ray_{r}")).collect();
            format!("frame,time,{}\n", rays.join(","))
        })
        .collect();
    let arm = matches!(cfg.kind, RobotKind::Arm(_));
    for (n, frame) in tape.frames.iter().enumerate().step_by(job.every) {
        sim.mirror_of(0, &measured(tape, frame, arm));
        for (camera, folder) in cameras.iter().zip(&folders) {
            let look = sim.look_of(0, camera);
            let (w, h) = (look.width, look.height);
            anyhow::ensure!(look.rgba.len() == w * h * 4, "a picture is incomplete");
            let file = folder.join(format!("frame_{n:06}.png"));
            let colours = image::ExtendedColorType::Rgba8;
            image::save_buffer(file, &look.rgba, w as u32, h as u32, colours)?;
        }
        for (lidar, text) in lidars.iter().zip(&mut scans) {
            let t = frame.t;
            let _ = write!(text, "{n},{t:.3}");
            for r in sim.ranges_now_of(0, lidar) {
                // Nothing in range: an empty cell.
                if r.is_finite() {
                    let _ = write!(text, ",{r:.3}");
                } else {
                    text.push(',');
                }
            }
            text.push('\n');
        }
    }
    if !lidars.is_empty() {
        let folder = episode.join("scans");
        std::fs::create_dir_all(&folder)?;
        for (lidar, text) in lidars.iter().zip(&scans) {
            std::fs::write(folder.join(format!("{}.csv", safe(&lidar.name))), text)?;
        }
    }
    Ok(())
}

/// Where `frame` had the robot and its joints, as a real robot would tell:
/// what the simulation follows without physics.
fn measured(tape: &Tape, frame: &Frame, arm: bool) -> Sensors {
    let (sin, cos) = (f64::from(frame.heading) / 2.0).sin_cos();
    let odom = (!arm).then(|| Odometry {
        pose: robo_msgs::Pose {
            position: frame.at.map(f64::from),
            orientation: [0.0, 0.0, sin, cos],
        },
        ..Default::default()
    });
    let same = !tape.joints.is_empty() && frame.joints.len() == tape.joints.len();
    let joints = same.then(|| JointState {
        name: tape.joints.clone(),
        position: frame.joints.iter().map(|&q| f64::from(q)).collect(),
        ..Default::default()
    });
    Sensors {
        odom,
        joints,
        ..Default::default()
    }
}

/// The table of every frame: time, where the robot was and which way it
/// faced, how fast it went, its joints and the Graphs window's values.
fn table(tape: &Tape) -> String {
    let mut text = String::from("frame,time,x,y,z,heading,ahead,sideways,turn");
    for name in &tape.joints {
        text.push(',');
        text.push_str(&cell(&format!("joint {name}")));
    }
    for name in &tape.names {
        text.push(',');
        text.push_str(&cell(name));
    }
    text.push('\n');
    for (n, frame) in tape.frames.iter().enumerate() {
        let [x, y, z] = frame.at;
        let (t, heading) = (frame.t, frame.heading);
        let _ = write!(text, "{n},{t:.3},{x:.4},{y:.4},{z:.4},{heading:.4}");
        match frame.moved {
            Some([ahead, side, turn]) => {
                let _ = write!(text, ",{ahead:.4},{side:.4},{turn:.4}");
            }
            None => text.push_str(",,,"),
        }
        for q in &frame.joints {
            let _ = write!(text, ",{q:.5}");
        }
        // Frames before the joints were known have none.
        for _ in frame.joints.len()..tape.joints.len() {
            text.push(',');
        }
        for i in 0..tape.names.len() {
            match frame.values.get(i).copied().flatten() {
                Some(v) => {
                    let _ = write!(text, ",{v}");
                }
                None => text.push(','),
            }
        }
        text.push('\n');
    }
    text
}

/// A name for a CSV header: in quotes when it has a comma or a quote.
fn cell(name: &str) -> String {
    if name.contains([',', '"', '\n']) {
        format!("\"{}\"", name.replace('"', "\"\""))
    } else {
        name.to_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_name_with_a_comma_is_quoted() {
        assert_eq!(cell("speed"), "speed");
        assert_eq!(cell("a,b"), "\"a,b\"");
        assert_eq!(cell("say \"hi\""), "\"say \"\"hi\"\"\"");
    }

    #[test]
    fn a_free_folder_gets_a_number() {
        let name = format!("robo-sim-dataset-{}", std::process::id());
        let base = std::env::temp_dir().join(name);
        let _ = std::fs::remove_dir_all(&base);
        assert_eq!(free(&base, "run"), base.join("run"));
        std::fs::create_dir_all(base.join("run")).unwrap();
        assert_eq!(free(&base, "run"), base.join("run 2"));
        let _ = std::fs::remove_dir_all(&base);
    }
}
