//! Scenes from other simulators.

use super::{mjcf, sdf};
use crate::Warnings;
use crate::mesh::{self, Triangle};
use crate::model::{Geometry, Pose, Shape};
use anyhow::{Context, bail, ensure};
use nalgebra::{Point3, Vector3};
use robo_sim::scene::{BoxItem, CylinderItem, MeshItem, Scene, Surface};
use std::f64::consts::TAU;
use std::fs;
use std::path::{Path, PathBuf};

/// Everything in a file of another simulator.
#[derive(Default)]
pub struct World {
    pub name: String,
    pub things: Vec<Thing>,
    /// Robots, which scenes here don't contain. One starts in this place.
    pub robots: Vec<(String, Pose)>,
}

pub struct Thing {
    /// Of something that can be moved.
    pub mass: Option<f64>,
    pub shapes: Vec<Shape>,
}

/// The largest floor, as far as a robot's map reaches.
const FLOOR: f32 = 80.0;

/// Makes a scene from a Gazebo world or a MuJoCo file. Returns the scene file.
pub fn import(file: &Path, scenes: &Path) -> anyhow::Result<(PathBuf, Warnings)> {
    let mut warnings = Warnings::new();
    let text =
        fs::read_to_string(file).with_context(|| format!("cannot read {}", file.display()))?;
    let mut world = if text.contains("<mujoco") {
        mjcf::read_world(file)
    } else if text.contains("<sdf") {
        sdf::read_world(file, &mut warnings)
    } else {
        bail!("only Gazebo worlds (SDF) and MuJoCo files (MJCF) can be imported as a scene")
    }
    .with_context(|| format!("in {}", file.display()))?;

    let id = crate::library::file_id(&crate::library::given_name(file))?;
    let target = scenes.join(format!("{id}.toml"));
    let folder = scenes.join(&id);
    ensure!(
        !target.exists() && !folder.exists(),
        "there already is a scene called '{id}'"
    );
    fs::create_dir_all(scenes)?;
    let generic = ["default", "world", "scene", "MuJoCo Model"];
    if generic.contains(&world.name.as_str()) {
        world.name = id.clone();
    }
    let result = build(&world, &folder, &mut warnings).and_then(|scene| {
        scene.save(&target)?;
        Scene::load(&target)
    });
    if let Err(e) = result {
        // Leave nothing half-finished behind.
        let _ = fs::remove_dir_all(&folder);
        let _ = fs::remove_file(&target);
        return Err(e);
    }
    Ok((target, warnings))
}

fn build(world: &World, folder: &Path, warnings: &mut Warnings) -> anyhow::Result<Scene> {
    let mut scene = Scene {
        name: world.name.replace('_', " "),
        floor: [0.0; 2],
        start: [0.0; 3],
        boxes: Vec::new(),
        cylinders: Vec::new(),
        meshes: Vec::new(),
        places: Vec::new(),
        zones: Vec::new(),
        robots: Vec::new(),
    };
    let mut add = Adder {
        scene: &mut scene,
        folder,
        reach: [0.0; 2],
        walls: Vec::new(),
        simpler: 0,
        stuck: 0,
        broken: 0,
    };
    for thing in &world.things {
        let mass = thing.mass.filter(|m| *m > 0.0);
        let loose = mass.filter(|_| thing.shapes.len() == 1);
        add.stuck += usize::from(mass.is_some() && loose.is_none() && !thing.shapes.is_empty());
        for s in &thing.shapes {
            add.shape(s, loose)?;
        }
    }
    let Adder {
        reach,
        walls,
        simpler,
        stuck,
        broken,
        ..
    } = add;
    if simpler > 0 {
        warnings.push(format!(
            "Loose objects that became boxes, because only simple shapes can be pushed: {simpler}."
        ));
    }
    if stuck > 0 {
        warnings.push(format!(
            "Objects that cannot be pushed, because they have several parts: {stuck}."
        ));
    }
    if broken > 0 {
        warnings.push(format!("3D files that could not be read: {broken}."));
    }
    let count = scene.boxes.len() + scene.cylinders.len() + scene.meshes.len();
    if let (0, Some((name, _))) = (count, world.robots.first()) {
        bail!("the file has no scene, only the robot '{name}'. Import it as a robot.");
    }
    ensure!(count > 0, "the file has no objects for a scene");

    scene.floor = reach.map(|r| (2.0 * r as f32 + 2.0).max(10.0).ceil());
    if scene.floor.iter().any(|f| *f > FLOOR) {
        scene.floor = scene.floor.map(|f| f.min(FLOOR));
        warnings.push(format!(
            "The scene is larger than {FLOOR} m. Robots can only use the middle."
        ));
    }
    if let Some((name, at)) = world.robots.first() {
        let t = at.translation;
        let heading = at.rotation.euler_angles().2.to_degrees();
        scene.start = [t.x as f32, t.y as f32, heading as f32];
        warnings.push(format!(
            "The robot '{name}' is not part of the scene, but yours starts in its place."
        ));
    } else {
        scene.start = free_place(&scene, &walls);
    }
    Ok(scene)
}

/// The place nearest to the middle with some room around it.
fn free_place(scene: &Scene, walls: &[Wall]) -> [f32; 3] {
    let edge = scene.floor[0].min(scene.floor[1]) / 2.0 - 0.5;
    let free = |at: [f32; 2], room: f32| {
        scene.clearance(at) > room && (walls.iter()).all(|[a, b]| distance([*a, *b], at) > room)
    };
    for room in [0.6, 0.4, 0.25] {
        for ring in 0..(edge / 0.25) as i32 {
            let r = ring as f32 * 0.25;
            for i in 0..(8 * ring).max(1) {
                let a = i as f32 * std::f32::consts::TAU / (8 * ring).max(1) as f32;
                let at = [r * a.cos(), r * a.sin()];
                if free(at, room) {
                    return [at[0], at[1], 0.0];
                }
            }
        }
    }
    [0.0; 3]
}

/// Two points of a 3D model, seen from above.
type Wall = [[f32; 2]; 2];

fn distance([a, b]: Wall, p: [f32; 2]) -> f32 {
    let (way, to) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
    let length = (way[0] * way[0] + way[1] * way[1]).max(1e-9);
    let s = ((to[0] * way[0] + to[1] * way[1]) / length).clamp(0.0, 1.0);
    (to[0] - s * way[0]).hypot(to[1] - s * way[1])
}

struct Adder<'a> {
    scene: &'a mut Scene,
    folder: &'a Path,
    /// How far the objects go from the middle.
    reach: [f64; 2],
    walls: Vec<Wall>,
    simpler: usize,
    stuck: usize,
    broken: usize,
}

impl Adder<'_> {
    fn shape(&mut self, s: &Shape, mass: Option<f64>) -> anyhow::Result<()> {
        let color = s.color.map(|c| [c[0], c[1], c[2]].map(|v| v as f32));
        let Ok(triangles) = triangles(&s.geometry) else {
            self.broken += 1;
            return Ok(());
        };
        let points = triangles.iter().flatten();
        let points = points.map(|p| Point3::from(p.map(f64::from)));
        let (low, high) = bounds(points.clone());
        let (world_low, world_high) = bounds(points.map(|p| s.pose * p));
        ensure!(
            world_low.iter().chain(&world_high).all(|v| v.is_finite()),
            "an object has no valid place or size"
        );
        // Part of the floor, which is there already.
        if world_high[2] < 0.02 {
            return Ok(());
        }
        for i in 0..2 {
            let far = world_low[i].abs().max(world_high[i].abs());
            self.reach[i] = self.reach[i].max(far);
        }

        let item = |pos: Vector3<f64>, size: [f64; 3], yaw: f64| BoxItem {
            pos: pos.map(|v| v as f32).into(),
            size: size.map(|v| v.max(0.001) as f32),
            yaw: yaw.to_degrees() as f32,
            pitch: 0.0,
            surface: Surface::Plain,
            mass: mass.map(|m| m as f32),
            metal: false,
            color,
            name: None,
            walk_to: None,
            speed: 1.0,
            walked: 0.0,
        };
        let at = s.pose.translation.vector;
        match &s.geometry {
            Geometry::Box(size) => {
                if let Some((size, yaw)) = upright_box(&s.pose, *size) {
                    self.scene.boxes.push(item(at, size, yaw));
                    return Ok(());
                }
            }
            Geometry::Cylinder { radius, length }
                if (s.pose.rotation * Vector3::z()).z.abs() > 0.9999 =>
            {
                self.scene.cylinders.push(CylinderItem {
                    pos: at.map(|v| v as f32).into(),
                    radius: *radius as f32,
                    height: *length as f32,
                    surface: Surface::Plain,
                    mass: mass.map(|m| m as f32),
                    metal: false,
                    color,
                    name: None,
                    person: false,
                    walk_to: None,
                    speed: 1.0,
                    walked: 0.0,
                });
                return Ok(());
            }
            _ => {}
        }
        if mass.is_some() {
            // Only boxes and cylinders can be pushed: use the box around it.
            self.simpler += 1;
            let size = [0, 1, 2].map(|i| high[i] - low[i]);
            let middle = [0, 1, 2].map(|i| (high[i] + low[i]) / 2.0);
            let (pos, size, yaw) = match upright_box(&s.pose, size) {
                Some((size, yaw)) => ((s.pose * Point3::from(middle)).coords, size, yaw),
                None => (
                    Vector3::from([0, 1, 2].map(|i| (world_high[i] + world_low[i]) / 2.0)),
                    [0, 1, 2].map(|i| world_high[i] - world_low[i]),
                    0.0,
                ),
            };
            self.scene.boxes.push(item(pos, size, yaw));
            return Ok(());
        }
        // Everything else becomes a 3D file of its own, already turned.
        fs::create_dir_all(self.folder)?;
        let name = format!("part_{}.stl", self.scene.meshes.len() + 1);
        let turned: Vec<Triangle> = (triangles.iter())
            .map(|t| {
                t.map(|p| {
                    let p = s.pose.rotation * Point3::from(p.map(f64::from));
                    [p.x as f32, p.y as f32, p.z as f32]
                })
            })
            .collect();
        for t in &turned {
            let z = t.map(|p| p[2] + at.z as f32);
            // High enough to drive under it, or flat on the floor.
            if z.iter().all(|z| *z > 2.0) || z.iter().all(|z| *z < 0.03) {
                continue;
            }
            let p = t.map(|p| [p[0] + at.x as f32, p[1] + at.y as f32]);
            self.walls
                .extend([[p[0], p[1]], [p[1], p[2]], [p[2], p[0]]]);
        }
        let file = self.folder.join(name);
        mesh::write_stl(&file, &turned)?;
        self.scene.meshes.push(MeshItem {
            file,
            pos: at.map(|v| v as f32).into(),
            yaw: 0.0,
            scale: 1.0,
            surface: Surface::Plain,
            color,
            y_up: false,
        });
        Ok(())
    }
}

fn bounds(points: impl Iterator<Item = Point3<f64>>) -> ([f64; 3], [f64; 3]) {
    let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for p in points {
        for i in 0..3 {
            low[i] = low[i].min(p[i]);
            high[i] = high[i].max(p[i]);
        }
    }
    (low, high)
}

/// The size and heading of a box that stands on one of its sides.
fn upright_box(pose: &Pose, size: [f64; 3]) -> Option<([f64; 3], f64)> {
    let axes = [Vector3::x(), Vector3::y(), Vector3::z()].map(|a| pose.rotation * a);
    let up = (0..3).find(|i| axes[*i].z.abs() > 0.9999)?;
    let (a, b) = ((up + 1) % 3, (up + 2) % 3);
    Some(([size[a], size[b], size[up]], axes[a].y.atan2(axes[a].x)))
}

/// The surface of a shape.
fn triangles(g: &Geometry) -> anyhow::Result<Vec<Triangle>> {
    /// Corners of round shapes.
    const N: usize = 24;
    let point = |p: [f64; 3]| p.map(|v| v as f32);
    let mut out = Vec::new();
    let quad = |out: &mut Vec<Triangle>, [a, b, c, d]: [[f32; 3]; 4]| {
        out.extend([[a, b, c], [a, c, d]]);
    };
    match g {
        Geometry::Box(size) => {
            let [x, y, z] = size.map(|s| s / 2.0);
            let p = |a: f64, b: f64, c: f64| point([a * x, b * y, c * z]);
            for s in [-1.0, 1.0] {
                quad(
                    &mut out,
                    [p(s, -s, -1.0), p(s, s, -1.0), p(s, s, 1.0), p(s, -s, 1.0)],
                );
                quad(
                    &mut out,
                    [p(s, s, -1.0), p(-s, s, -1.0), p(-s, s, 1.0), p(s, s, 1.0)],
                );
                quad(
                    &mut out,
                    [p(-1.0, -s, s), p(1.0, -s, s), p(1.0, s, s), p(-1.0, s, s)],
                );
            }
        }
        Geometry::Cylinder { radius, length } => {
            let p = |i: usize, r: f64, side: f64| {
                let (sin, cos) = (i as f64 * TAU / N as f64).sin_cos();
                point([r * cos, r * sin, side * length / 2.0])
            };
            for i in 0..N {
                let r = *radius;
                quad(
                    &mut out,
                    [
                        p(i, r, -1.0),
                        p(i + 1, r, -1.0),
                        p(i + 1, r, 1.0),
                        p(i, r, 1.0),
                    ],
                );
                out.push([p(i, r, 1.0), p(i + 1, r, 1.0), p(0, 0.0, 1.0)]);
                out.push([p(i + 1, r, -1.0), p(i, r, -1.0), p(0, 0.0, -1.0)]);
            }
        }
        Geometry::Sphere(r) => {
            let p = |i: usize, j: usize| {
                let (sin, cos) = (i as f64 * TAU / N as f64).sin_cos();
                let (up, side) = ((j as f64 / (N / 2) as f64 - 0.5) * TAU / 2.0).sin_cos();
                point([r * side * cos, r * side * sin, r * up])
            };
            for i in 0..N {
                for j in 0..N / 2 {
                    quad(
                        &mut out,
                        [p(i, j), p(i + 1, j), p(i + 1, j + 1), p(i, j + 1)],
                    );
                }
            }
        }
        Geometry::Mesh { file, scale, pose } => {
            for part in mesh::load(file, *scale, pose)? {
                out.extend(part.triangles);
            }
            ensure!(!out.is_empty(), "the mesh is empty");
        }
    }
    Ok(out)
}
