//! MuJoCo's MJCF files.

use crate::Warnings;
use crate::model::{Geometry, Inertial, Joint, JointKind, Link, Model, Pose, Shape};
use anyhow::{Context, bail};
use mjcf_rs::assets::Mesh;
use mjcf_rs::body::{Geom, GeomType, InertiaSpec, JointType};
use nalgebra::{Matrix3, Quaternion, Rotation3, Translation3, UnitQuaternion, Vector3};
use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};

pub fn read(file: &Path, warnings: &mut Warnings) -> anyhow::Result<Model> {
    let source = mjcf_rs::Model::from_file(file).map_err(|e| anyhow::anyhow!("{e}"))?;
    let folder = file.parent().unwrap_or(Path::new("."));
    let mesh_dir = match source
        .compiler
        .mesh_dir
        .as_ref()
        .or(source.compiler.asset_dir.as_ref())
    {
        Some(dir) => folder.join(dir),
        None => folder.to_owned(),
    };
    let meshes: HashMap<String, &Mesh> = source
        .assets
        .meshes
        .iter()
        .filter_map(|m| Some((mesh_name(m)?, m)))
        .collect();
    let colors: HashMap<&str, [f64; 4]> = (source.assets.materials.iter())
        .filter_map(|m| Some((m.name.as_deref()?, m.rgba?)))
        .collect();

    let mut model = Model {
        name: source.name.clone().unwrap_or_else(|| "robot".into()),
        ..Default::default()
    };
    let roots: Vec<usize> = source
        .bodies_iter()
        .filter(|(_, b)| b.parent == Some(0))
        .map(|(i, _)| i)
        .collect();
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
            let Some((geometry, at)) = geometry(g, &meshes, &mesh_dir)? else {
                continue;
            };
            let color = g
                .rgba
                .or_else(|| colors.get(g.material.as_deref()?).copied());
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

fn geometry(
    g: &Geom,
    meshes: &HashMap<String, &Mesh>,
    mesh_dir: &Path,
) -> anyhow::Result<Option<(Geometry, Pose)>> {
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
            let mesh = meshes
                .get(name)
                .with_context(|| format!("the mesh '{name}' is missing"))?;
            let file: PathBuf = mesh_dir.join(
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
