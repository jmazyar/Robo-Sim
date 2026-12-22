//! URDF and xacro files.

use crate::Warnings;
use crate::model::{Geometry, Inertial, Joint, JointKind, Link, Model, Pose, Shape};
use anyhow::{Context, bail};
use nalgebra::{Matrix3, Translation3, UnitQuaternion, Vector3};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use urdf_rs::JointType;

pub fn read_xacro(file: &Path, root: &Path, warnings: &mut Warnings) -> anyhow::Result<Model> {
    let root = root.canonicalize()?;
    let file = file.canonicalize()?;
    let mut options = xacro::XacroOptions::without_environment();
    for (name, folder) in packages(&root) {
        // Folders with names that no package can have are not packages.
        let _ = options.insert_package(&name, &folder);
    }
    // Includes are read from below the file's folder, which keeps the drive of
    // paths that start with `/` on Windows.
    let folder = file.parent().context("the file is in no folder")?;
    let text = std::fs::read_to_string(&file)?;
    let expanded = xacro::process_str(&text, folder, &options)
        .map_err(|e| anyhow::anyhow!("cannot expand the xacro file: {e}"))?;
    parse(expanded.xml(), &file, &root, warnings)
}

pub fn read(file: &Path, root: &Path, warnings: &mut Warnings) -> anyhow::Result<Model> {
    parse(&std::fs::read_to_string(file)?, file, root, warnings)
}

/// Every folder below `root` can be a ROS package, by its name.
fn packages(root: &Path) -> HashMap<String, PathBuf> {
    let mut found = HashMap::new();
    let mut open = vec![(root.to_owned(), 0)];
    // Stops early when someone imports from a folder with everything in it.
    let mut looked = 0;
    while let Some((dir, depth)) = open.pop().filter(|_| looked < 5000) {
        looked += 1;
        if let Some(name) = dir.file_name() {
            let name = name.to_string_lossy().into_owned();
            // A folder that says it is a package wins over one that only has
            // the right name.
            if dir.join("package.xml").exists() || !found.contains_key(&name) {
                found.insert(name, dir.clone());
            }
        }
        if depth < 5 {
            let entries = std::fs::read_dir(&dir).into_iter().flatten().flatten();
            open.extend(
                entries
                    .map(|e| e.path())
                    .filter(|p| p.is_dir())
                    .map(|p| (p, depth + 1)),
            );
        }
    }
    found
}

fn parse(xml: &str, file: &Path, root: &Path, warnings: &mut Warnings) -> anyhow::Result<Model> {
    let robot = urdf_rs::read_from_string(xml)?;
    let packages = packages(root);
    let folder = file.parent().unwrap_or(Path::new("."));
    let find = |name: &str| -> anyhow::Result<PathBuf> {
        let path = if let Some(rest) = name.strip_prefix("package://") {
            let (package, rest) = rest
                .split_once('/')
                .context("a mesh has an invalid address")?;
            // A package that is not here, such as one that stayed on the
            // robot, leaves the mesh missing. A simple shape stands in for it.
            match packages.get(package) {
                Some(dir) => dir.join(rest),
                None => folder.join("missing").join(package).join(rest),
            }
        } else {
            folder.join(name.strip_prefix("file://").unwrap_or(name))
        };
        Ok(path)
    };

    let palette: HashMap<&str, [f64; 4]> = robot
        .materials
        .iter()
        .filter_map(|m| Some((m.name.as_str(), *m.color.as_ref()?.rgba)))
        .collect();
    let geometry = |g: &urdf_rs::Geometry| -> anyhow::Result<Geometry> {
        Ok(match g {
            urdf_rs::Geometry::Box { size } => Geometry::Box(**size),
            urdf_rs::Geometry::Cylinder { radius, length } => Geometry::Cylinder {
                radius: *radius,
                length: *length,
            },
            urdf_rs::Geometry::Capsule { radius, length } => Geometry::Cylinder {
                radius: *radius,
                length: length + 2.0 * radius,
            },
            urdf_rs::Geometry::Sphere { radius } => Geometry::Sphere(*radius),
            urdf_rs::Geometry::Mesh { filename, scale } => Geometry::Mesh {
                file: find(filename)?,
                scale: scale.map_or([1.0; 3], |s| *s),
                pose: Pose::identity(),
            },
        })
    };

    let mut links = Vec::new();
    for l in &robot.links {
        let mut link = Link {
            name: l.name.clone(),
            ..Default::default()
        };
        if l.inertial.mass.value > 0.0 {
            let i = &l.inertial.inertia;
            link.inertial = Some(Inertial {
                pose: pose(&l.inertial.origin),
                mass: l.inertial.mass.value,
                inertia: Matrix3::new(
                    i.ixx, i.ixy, i.ixz, //
                    i.ixy, i.iyy, i.iyz, //
                    i.ixz, i.iyz, i.izz,
                ),
            });
        }
        for v in &l.visual {
            let color = v.material.as_ref().and_then(|m| {
                m.color
                    .as_ref()
                    .map(|c| *c.rgba)
                    .or_else(|| palette.get(m.name.as_str()).copied())
            });
            link.visuals.push(Shape {
                pose: pose(&v.origin),
                geometry: geometry(&v.geometry)?,
                color,
            });
        }
        for c in &l.collision {
            link.collisions.push(Shape {
                pose: pose(&c.origin),
                geometry: geometry(&c.geometry)?,
                color: None,
            });
        }
        links.push(link);
    }

    let mut joints = Vec::new();
    let mut coupled = 0;
    for j in &robot.joints {
        let kind = match j.joint_type {
            JointType::Fixed => JointKind::Fixed,
            JointType::Revolute => JointKind::Revolute,
            JointType::Continuous => JointKind::Continuous,
            JointType::Prismatic => JointKind::Prismatic,
            _ => bail!("joint '{}' has an unsupported type", j.name),
        };
        coupled += usize::from(j.mimic.is_some());
        joints.push(Joint {
            name: j.name.clone(),
            kind,
            parent: j.parent.link.clone(),
            child: j.child.link.clone(),
            origin: pose(&j.origin),
            axis: Vector3::from(*j.axis.xyz),
            min: j.limit.lower,
            max: j.limit.upper,
            speed: Some(j.limit.velocity).filter(|v| *v > 0.0),
            effort: Some(j.limit.effort).filter(|v| *v > 0.0),
        });
    }
    if coupled > 0 {
        warnings.push(format!(
            "{coupled} joints are coupled to others. They move on their own here."
        ));
    }
    Ok(Model {
        name: robot.name.clone(),
        links,
        joints,
    })
}

fn pose(p: &urdf_rs::Pose) -> Pose {
    let [r, pitch, y] = *p.rpy;
    Pose::from_parts(
        Translation3::from(Vector3::from(*p.xyz)),
        UnitQuaternion::from_euler_angles(r, pitch, y),
    )
}
