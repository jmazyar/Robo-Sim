//! MuJoCo's MJCF files.

use super::world::{Thing, World};
use crate::Warnings;
use crate::model::{Geometry, Inertial, Joint, JointKind, Link, Model, Pose, Shape};
use anyhow::{Context, bail};
use mjcf_rs::assets::Mesh;
use mjcf_rs::body::{Geom, GeomType, InertiaSpec, JointType};
use nalgebra::{Matrix3, Quaternion, Rotation3, Translation3, UnitQuaternion, Vector3};
use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;
use std::path::{Path, PathBuf};

/// The 3D files and colours of a MuJoCo file.
struct Assets<'a> {
    folder: PathBuf,
    meshes: HashMap<String, &'a Mesh>,
    colors: HashMap<&'a str, [f64; 4]>,
}

impl<'a> Assets<'a> {
    fn of(source: &'a mjcf_rs::Model, file: &Path) -> Self {
        let folder = file.parent().unwrap_or(Path::new("."));
        let c = &source.compiler;
        Self {
            folder: match c.mesh_dir.as_ref().or(c.asset_dir.as_ref()) {
                Some(dir) => folder.join(dir),
                None => folder.to_owned(),
            },
            meshes: (source.assets.meshes.iter())
                .filter_map(|m| Some((mesh_name(m)?, m)))
                .collect(),
            colors: (source.assets.materials.iter())
                .filter_map(|m| Some((m.name.as_deref()?, m.rgba?)))
                .collect(),
        }
    }

    fn color(&self, g: &Geom) -> Option<[f64; 4]> {
        (g.rgba).or_else(|| self.colors.get(g.material.as_deref()?).copied())
    }
}

fn load(file: &Path) -> anyhow::Result<mjcf_rs::Model> {
    mjcf_rs::Model::from_file(file).map_err(|e| anyhow::anyhow!("{e}"))
}

/// Reads the objects around a robot.
pub fn read_world(file: &Path) -> anyhow::Result<World> {
    let source = load(file)?;
    let assets = Assets::of(&source, file);
    let mut world = World {
        name: source.name.clone().unwrap_or_else(|| "MuJoCo scene".into()),
        ..Default::default()
    };
    // Every body belongs to the outermost body that contains it.
    let mut outer: Vec<(usize, Pose)> = Vec::new();
    for (id, entry) in source.bodies.iter().enumerate() {
        let at = match entry.parent {
            None => (0, Pose::identity()),
            Some(0) => (id, pose(&entry.body.pose)),
            Some(p) => {
                let (top, at) = *outer.get(p).context("a body comes before its parent")?;
                (top, at * pose(&entry.body.pose))
            }
        };
        outer.push(at);
    }
    for (top, entry) in source.bodies.iter().enumerate() {
        if top != 0 && entry.parent != Some(0) {
            continue;
        }
        let parts = || (source.bodies.iter().zip(&outer)).filter(|(_, (t, _))| *t == top);
        let moving = parts().any(|(b, _)| {
            let hinge = |t| matches!(t, JointType::Hinge | JointType::Slide | JointType::Ball);
            b.body.joints.iter().any(|j| hinge(j.type_))
        });
        if moving {
            let name = entry.body.name.clone().unwrap_or_else(|| "robot".into());
            world.robots.push((name, outer[top].1));
            continue;
        }
        let (mut shapes, mut mass) = (Vec::new(), 0.0);
        for (b, (_, at)) in parts() {
            let mut of_shapes = 0.0;
            for g in &b.body.geoms {
                let Some((geometry, inner)) = geometry(g, &assets)? else {
                    continue;
                };
                of_shapes +=
                    (g.mass).unwrap_or_else(|| g.density.unwrap_or(1000.0) * volume(&geometry));
                // Shapes that only decorate another one.
                let solid = g.contype != 0 || g.conaffinity != 0;
                let other = (b.body.geoms.iter()).any(|g| g.contype != 0 || g.conaffinity != 0);
                let color = assets.color(g);
                if (solid || !other) && color.is_none_or(|c| solid || c[3] > 0.0) {
                    shapes.push(Shape {
                        pose: at * inner,
                        geometry,
                        color,
                    });
                }
            }
            mass += b.body.inertial.as_ref().map_or(of_shapes, |i| i.mass);
        }
        let free = !entry.body.joints.is_empty();
        if top == 0 {
            // Separate objects, not one with many parts.
            let alone = |s| Thing {
                mass: None,
                shapes: vec![s],
            };
            world.things.extend(shapes.into_iter().map(alone));
        } else {
            world.things.push(Thing {
                mass: free.then_some(mass),
                shapes,
            });
        }
    }
    Ok(world)
}

fn volume(g: &Geometry) -> f64 {
    match g {
        Geometry::Box([x, y, z]) => x * y * z,
        Geometry::Cylinder { radius, length } => PI * radius * radius * length,
        Geometry::Sphere(r) => 4.0 / 3.0 * PI * r.powi(3),
        // A guess: as heavy as a small box of wood.
        Geometry::Mesh { .. } => 0.001,
    }
}

pub fn read(file: &Path, warnings: &mut Warnings) -> anyhow::Result<Model> {
    let source = load(file)?;
    let assets = Assets::of(&source, file);

    let mut model = Model {
        name: source.name.clone().unwrap_or_else(|| "robot".into()),
        ..Default::default()
    };
    let mut roots: Vec<usize> = source
        .bodies_iter()
        .filter(|(_, b)| b.parent == Some(0))
        .map(|(i, _)| i)
        .collect();
    // Of several things in a scene, take the robot: whatever has joints, or
    // else the first one.
    let mut outer = vec![0; source.bodies.len()];
    for (id, entry) in source.bodies_iter() {
        outer[id] = match entry.parent {
            Some(p) if p != 0 => outer[p],
            _ => id,
        };
    }
    let mut jointed = HashSet::new();
    for (id, entry) in source.bodies_iter() {
        let moves =
            |j: &mjcf_rs::body::Joint| matches!(j.type_, JointType::Hinge | JointType::Slide);
        if entry.body.joints.iter().any(moves) {
            jointed.insert(outer[id]);
        }
    }
    if jointed.is_empty() {
        roots.truncate(1);
    } else {
        roots.retain(|r| jointed.contains(r));
    }
    if roots.is_empty() {
        bail!("the file describes no robot");
    }
    let several = roots.len() > 1;
    if several {
        model.links.push(Link {
            name: "world".into(),
            ..Default::default()
        });
    }

    let mut used = HashSet::from(["world".to_string()]);
    let mut unique = |name: Option<&str>, fallback: String| {
        let base = name.map_or(fallback, str::to_owned);
        let mut name = base.clone();
        let mut n = 1;
        while !used.insert(name.clone()) {
            n += 1;
            name = format!("{base}_{n}");
        }
        name
    };

    // A URDF link's origin is its joint, an MJCF body's need not be. `shift`
    // is the link's origin within the body.
    let mut placed: HashMap<usize, (String, Vector3<f64>)> = HashMap::new();
    let mut skipped = 0;
    for (id, entry) in source.bodies_iter() {
        if !roots.contains(&outer[id]) {
            continue;
        }
        let body = &entry.body;
        let name = unique(body.name.as_deref(), format!("body_{id}"));
        let mut parent = match entry.parent {
            Some(0) | None => several.then(|| ("world".to_string(), Vector3::zeros())),
            Some(p) => Some(
                placed
                    .get(&p)
                    .context("a body comes before its parent")?
                    .clone(),
            ),
        };
        let moving: Vec<_> = body
            .joints
            .iter()
            .filter(|j| matches!(j.type_, JointType::Hinge | JointType::Slide))
            .collect();
        skipped += body
            .joints
            .iter()
            .filter(|j| j.type_ == JointType::Ball)
            .count();

        let mut shift = Vector3::zeros();
        if let Some((parent_name, parent_shift)) = parent.take() {
            // From the parent link's origin to this body.
            let mut to_body = Pose::from(Translation3::from(-parent_shift)) * pose(&body.pose);
            if moving.is_empty() {
                model.joints.push(Joint {
                    name: unique(Some(&format!("{name}_fixed")), String::new()),
                    kind: JointKind::Fixed,
                    parent: parent_name,
                    child: name.clone(),
                    origin: to_body,
                    axis: Vector3::z(),
                    min: 0.0,
                    max: 0.0,
                    speed: None,
                    effort: None,
                });
            } else {
                let mut from = parent_name;
                for (i, j) in moving.iter().enumerate() {
                    let at = Vector3::from(j.pos);
                    let last = i + 1 == moving.len();
                    let child = if last {
                        name.clone()
                    } else {
                        // Several joints in one body need links in between.
                        let between = unique(Some(&format!("{name}_part{}", i + 1)), String::new());
                        model.links.push(Link {
                            name: between.clone(),
                            inertial: Some(Inertial {
                                pose: Pose::identity(),
                                mass: 0.01,
                                inertia: Matrix3::identity() * 1e-5,
                            }),
                            ..Default::default()
                        });
                        between
                    };
                    let limited = j
                        .limited
                        .resolve(source.compiler.autolimits, j.range.is_some());
                    let range = j.range.filter(|_| limited);
                    let joint_name = unique(j.name.as_deref(), format!("{child}_joint"));
                    let effort = source
                        .actuators
                        .iter()
                        .find(|a| a.joint.as_deref() == j.name.as_deref() && j.name.is_some())
                        .and_then(|a| a.force_range)
                        .map(|r| r[1].abs().max(r[0].abs()));
                    model.joints.push(Joint {
                        name: joint_name,
                        kind: match (j.type_, range) {
                            (JointType::Slide, _) => JointKind::Prismatic,
                            (_, Some(_)) => JointKind::Revolute,
                            _ => JointKind::Continuous,
                        },
                        parent: from,
                        child: child.clone(),
                        origin: to_body * Translation3::from(at),
                        axis: Vector3::from(j.axis),
                        min: range.map_or(-1.0, |r| r[0]),
                        max: range.map_or(1.0, |r| r[1]),
                        speed: None,
                        effort,
                    });
                    from = child;
                    shift = at;
                    // The next joint starts from this one's origin.
                    to_body = Pose::from(Translation3::from(-at));
                }
            }
        }
        let back = Pose::from(Translation3::from(-shift));

        let mut link = Link {
            name: name.clone(),
            ..Default::default()
        };
        if let Some(i) = &body.inertial {
            link.inertial = Some(Inertial {
                pose: back * pose(&i.pose),
                mass: i.mass,
                inertia: match i.inertia {
                    InertiaSpec::Diagonal(d) => Matrix3::from_diagonal(&Vector3::from(d)),
                    InertiaSpec::Full([xx, yy, zz, xy, xz, yz]) => {
                        Matrix3::new(xx, xy, xz, xy, yy, yz, xz, yz, zz)
                    }
                },
            });
        }
        for g in &body.geoms {
            let Some((geometry, at)) = geometry(g, &assets)? else {
                continue;
            };
            // Without an own value, a body weighs as much as its shapes.
            let mass = g.mass.or_else(|| {
                let solid = g.contype != 0 && !matches!(geometry, Geometry::Mesh { .. });
                solid.then(|| g.density.unwrap_or(1000.0) * volume(&geometry))
            });
            if let Some(mass) = mass.filter(|m| *m > 0.0)
                && body.inertial.is_none()
            {
                // Close enough: a ball of the same volume.
                let square = (volume(&geometry) * 0.75 / PI).powf(2.0 / 3.0);
                let part = Inertial {
                    pose: back * at,
                    mass,
                    inertia: Matrix3::identity() * (0.4 * mass * square),
                };
                link.inertial = Some(link.inertial.map_or(part.clone(), |i| i.with(&part)));
            }
            let color = assets.color(g);
            // Such shapes only carry mass.
            let shown = color.is_none_or(|c| c[3] > 0.0);
            if !shown && g.contype == 0 && g.conaffinity == 0 {
                continue;
            }
            let shape = Shape {
                pose: back * at,
                geometry,
                color,
            };
            if g.contype == 0 && g.conaffinity == 0 {
                link.visuals.push(shape);
            } else {
                link.collisions.push(shape);
            }
        }
        model.links.push(link);
        // Named points, such as where a tool is attached.
        for s in &body.sites {
            let Some(site) = s.name.as_deref() else {
                continue;
            };
            let site = unique(Some(site), String::new());
            model.joints.push(Joint {
                name: unique(Some(&format!("{site}_fixed")), String::new()),
                kind: JointKind::Fixed,
                parent: name.clone(),
                child: site.clone(),
                origin: back * pose(&s.pose),
                axis: Vector3::z(),
                min: 0.0,
                max: 0.0,
                speed: None,
                effort: None,
            });
            model.links.push(Link {
                name: site,
                ..Default::default()
            });
        }
        placed.insert(id, (name, shift));
    }
    if skipped > 0 {
        warnings.push(format!(
            "{skipped} ball joints are not supported and stay fixed."
        ));
    }
    Ok(model)
}

fn mesh_name(m: &Mesh) -> Option<String> {
    m.name.clone().or_else(|| {
        Some(
            Path::new(m.file.as_ref()?)
                .file_stem()?
                .to_string_lossy()
                .into_owned(),
        )
    })
}

fn geometry(g: &Geom, assets: &Assets) -> anyhow::Result<Option<(Geometry, Pose)>> {
    let mut at = pose(&g.pose);
    let [a, b, c] = g.size;
    let mut half = b;
    if let Some([x1, y1, z1, x2, y2, z2]) = g.fromto {
        let (p, q) = (Vector3::new(x1, y1, z1), Vector3::new(x2, y2, z2));
        let along = q - p;
        half = along.norm() / 2.0;
        let turn = Rotation3::rotation_between(&Vector3::z(), &along).unwrap_or_else(|| {
            Rotation3::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI)
        });
        at = Pose::from_parts(((p + q) / 2.0).into(), turn.into());
    }
    let shape = match g.type_ {
        GeomType::Sphere => Geometry::Sphere(a),
        GeomType::Box => Geometry::Box([2.0 * a, 2.0 * b, 2.0 * c]),
        GeomType::Cylinder => Geometry::Cylinder {
            radius: a,
            length: 2.0 * half,
        },
        GeomType::Capsule => Geometry::Cylinder {
            radius: a,
            length: 2.0 * (half + a),
        },
        GeomType::Ellipsoid => Geometry::Sphere(a.max(b).max(c)),
        GeomType::Mesh => {
            let name = g.mesh.as_deref().context("a shape names no mesh")?;
            let mesh = (assets.meshes)
                .get(name)
                .with_context(|| format!("the mesh '{name}' is missing"))?;
            let file: PathBuf = assets.folder.join(
                mesh.file
                    .as_deref()
                    .with_context(|| format!("the mesh '{name}' has no file"))?,
            );
            let scale = if mesh.scale == [0.0; 3] {
                [1.0; 3]
            } else {
                mesh.scale
            };
            Geometry::Mesh {
                file,
                scale,
                pose: pose(&mesh.refpose).inverse(),
            }
        }
        // Ground planes and height fields are not part of a robot.
        _ => return Ok(None),
    };
    Ok(Some((shape, at)))
}

fn pose(p: &mjcf_rs::Pose) -> Pose {
    let (t, q) = (p.translation, p.rotation);
    Pose::from_parts(
        Translation3::new(t.x, t.y, t.z),
        UnitQuaternion::try_new(Quaternion::new(q.w, q.x, q.y, q.z), 1e-9).unwrap_or_default(),
    )
}
