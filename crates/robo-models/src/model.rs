//! The common form of all imported models, and how it is written as URDF.

use crate::{Warnings, mesh};
use anyhow::{Context, bail, ensure};
use nalgebra::{Isometry3, Matrix3, Vector3};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

pub type Pose = Isometry3<f64>;

#[derive(Debug, Default)]
pub struct Model {
    pub name: String,
    pub links: Vec<Link>,
    pub joints: Vec<Joint>,
}

#[derive(Debug, Default)]
pub struct Link {
    pub name: String,
    pub inertial: Option<Inertial>,
    pub visuals: Vec<Shape>,
    pub collisions: Vec<Shape>,
}

#[derive(Clone, Debug)]
pub struct Inertial {
    pub pose: Pose,
    pub mass: f64,
    pub inertia: Matrix3<f64>,
}

impl Inertial {
    /// Both together as one solid body.
    pub fn with(&self, other: &Self) -> Self {
        let mass = self.mass + other.mass;
        let point = |i: &Self| i.pose.translation.vector;
        let middle = (point(self) * self.mass + point(other) * other.mass) / mass.max(1e-9);
        let part = |i: &Self| {
            let r = i.pose.rotation.to_rotation_matrix();
            let d = point(i) - middle;
            let away = Matrix3::identity() * d.norm_squared() - d * d.transpose();
            r.matrix() * i.inertia * r.matrix().transpose() + away * i.mass
        };
        Self {
            pose: Pose::translation(middle.x, middle.y, middle.z),
            mass,
            inertia: part(self) + part(other),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Shape {
    pub pose: Pose,
    pub geometry: Geometry,
    pub color: Option<[f64; 4]>,
}

#[derive(Clone, Debug)]
pub enum Geometry {
    /// Full length, width and height.
    Box([f64; 3]),
    /// Along z, with its full length.
    Cylinder {
        radius: f64,
        length: f64,
    },
    Sphere(f64),
    /// `pose` is applied to the mesh after scaling.
    Mesh {
        file: PathBuf,
        scale: [f64; 3],
        pose: Pose,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointKind {
    Fixed,
    Revolute,
    Continuous,
    Prismatic,
}

#[derive(Clone, Debug)]
pub struct Joint {
    pub name: String,
    pub kind: JointKind,
    pub parent: String,
    pub child: String,
    pub origin: Pose,
    pub axis: Vector3<f64>,
    pub min: f64,
    pub max: f64,
    pub speed: Option<f64>,
    pub effort: Option<f64>,
}

pub(crate) const GREY: [f64; 4] = [0.7, 0.72, 0.75, 1.0];

impl Model {
    /// The link that is not a child of any joint.
    pub fn root(&self) -> Option<&str> {
        let children: HashSet<&str> = self.joints.iter().map(|j| j.child.as_str()).collect();
        self.links
            .iter()
            .map(|l| l.name.as_str())
            .find(|l| !children.contains(l))
    }

    /// Links without children: candidates for an arm's tool.
    pub fn tips(&self) -> Vec<&str> {
        let parents: HashSet<&str> = self.joints.iter().map(|j| j.parent.as_str()).collect();
        self.links
            .iter()
            .map(|l| l.name.as_str())
            .filter(|l| !parents.contains(l))
            .collect()
    }

    /// The moving joints from the base to `link`.
    pub fn chain(&self, link: &str) -> Vec<&Joint> {
        let mut out = Vec::new();
        let mut at = link;
        while let Some(j) = self.joints.iter().find(|j| j.child == at) {
            if j.kind != JointKind::Fixed {
                out.push(j);
            }
            at = &j.parent;
            if out.len() > self.joints.len() {
                break;
            }
        }
        out.reverse();
        out
    }

    pub fn mesh_files(&self) -> impl Iterator<Item = &Path> {
        let shapes = self
            .links
            .iter()
            .flat_map(|l| l.visuals.iter().chain(&l.collisions));
        shapes.filter_map(|s| match &s.geometry {
            Geometry::Mesh { file, .. } => Some(file.as_path()),
            _ => None,
        })
    }

    pub fn mass(&self) -> f64 {
        self.links
            .iter()
            .filter_map(|l| l.inertial.as_ref())
            .map(|i| i.mass)
            .sum()
    }

    /// Where every link is for these joint positions. Joints that are not named
    /// are at 0.
    pub fn poses(&self, joints: &BTreeMap<String, f64>) -> anyhow::Result<HashMap<&str, Pose>> {
        let mut at: HashMap<&str, Pose> = HashMap::new();
        at.insert(
            self.root().context("the model has no root")?,
            Pose::identity(),
        );
        for _ in &self.joints {
            for j in &self.joints {
                if let Some(parent) = at.get(j.parent.as_str()) {
                    let q = joints.get(&j.name).copied().unwrap_or(0.0);
                    let moved = match j.kind {
                        JointKind::Fixed => Pose::identity(),
                        JointKind::Prismatic => {
                            Pose::translation(q * j.axis.x, q * j.axis.y, q * j.axis.z)
                        }
                        _ => Pose::rotation(j.axis * q),
                    };
                    let child = parent * j.origin * moved;
                    at.insert(&j.child, child);
                }
            }
            if at.len() == self.links.len() {
                break;
            }
        }
        Ok(at)
    }

    /// The corners of the box around the model when all joints are at 0.
    pub fn bounds(&self) -> anyhow::Result<([f64; 3], [f64; 3])> {
        self.bounds_of(|l| &l.visuals)
    }

    pub(crate) fn bounds_of(
        &self,
        shapes: impl Fn(&Link) -> &Vec<Shape>,
    ) -> anyhow::Result<([f64; 3], [f64; 3])> {
        let at = self.poses(&BTreeMap::new())?;
        let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for l in &self.links {
            for s in shapes(l) {
                let link = (at.get(l.name.as_str()))
                    .with_context(|| format!("link '{}' is not joined to the others", l.name))?;
                let pose = link * s.pose;
                let [x, y, z] = match &s.geometry {
                    Geometry::Box(size) => size.map(|s| s / 2.0),
                    Geometry::Cylinder { radius, length } => [*radius, *radius, length / 2.0],
                    Geometry::Sphere(r) => [*r; 3],
                    Geometry::Mesh {
                        file,
                        scale,
                        pose: inner,
                    } => {
                        for part in mesh::load(file, *scale, inner)? {
                            for p in part.triangles.iter().flatten() {
                                let p = pose * nalgebra::Point3::from(p.map(f64::from));
                                for i in 0..3 {
                                    low[i] = low[i].min(p[i]);
                                    high[i] = high[i].max(p[i]);
                                }
                            }
                        }
                        continue;
                    }
                };
                for corner in 0..8 {
                    let sign = |bit: i32| if corner & bit == 0 { -1.0 } else { 1.0 };
                    let p = nalgebra::Point3::new(x * sign(1), y * sign(2), z * sign(4));
                    let p = pose * p;
                    for i in 0..3 {
                        low[i] = low[i].min(p[i]);
                        high[i] = high[i].max(p[i]);
                    }
                }
            }
        }
        ensure!(low[0] < high[0], "the model has no shapes");
        Ok((low, high))
    }

    /// Checks the structure, and fills in what makers often leave out.
    pub(crate) fn complete(
        &mut self,
        speed: Option<f64>,
        warnings: &mut Warnings,
    ) -> anyhow::Result<()> {
        ensure!(!self.links.is_empty(), "the file describes no robot");
        let mut names = HashSet::new();
        for l in &self.links {
            ensure!(
                names.insert(l.name.as_str()),
                "two links are named '{}'",
                l.name
            );
        }
        let mut children = HashSet::new();
        for j in &self.joints {
            for l in [&j.parent, &j.child] {
                ensure!(
                    names.contains(l.as_str()),
                    "joint '{}' refers to the missing link '{l}'",
                    j.name
                );
            }
            ensure!(
                children.insert(j.child.as_str()),
                "link '{}' has two parents",
                j.child
            );
        }
        ensure!(
            self.links.len() - self.joints.len() == 1,
            "the links do not form a single tree"
        );
        // Such as a joint that hangs a link on itself: then some links cannot
        // be reached from the root.
        ensure!(
            self.poses(&BTreeMap::new())?.len() == self.links.len(),
            "the links do not form a single tree"
        );

        let mut no_speed = 0;
        for j in self
            .joints
            .iter_mut()
            .filter(|j| j.kind != JointKind::Fixed)
        {
            ensure!(j.axis.norm() > 1e-6, "joint '{}' has no axis", j.name);
            j.axis.normalize_mut();
            if j.kind != JointKind::Continuous {
                ensure!(j.min <= j.max, "joint '{}' has its limits swapped", j.name);
            }
            if !j.speed.is_some_and(|s| s > 0.0) {
                no_speed += usize::from(speed.is_none());
                j.speed = Some(speed.unwrap_or(1.0));
            }
        }
        if no_speed > 0 {
            warnings.push(format!(
                "{no_speed} joints have no speed limit in the file. Using 1 rad/s."
            ));
        }

        let (mut simple, mut boxes) = (0, 0);
        let mut no_mass = Vec::new();
        for l in &mut self.links {
            // Some makers leave placeholders without a size.
            let real = |s: &Shape| match &s.geometry {
                Geometry::Box(size) => size.iter().all(|v| *v > 0.0),
                Geometry::Cylinder { radius, length } => *radius > 0.0 && *length > 0.0,
                Geometry::Sphere(r) => *r > 0.0,
                Geometry::Mesh { .. } => true,
            };
            l.visuals.retain(real);
            l.collisions.retain(real);
            let solid = !l.visuals.is_empty() || !l.collisions.is_empty();
            let valid = l.inertial.as_ref().is_some_and(|i| i.mass > 0.0);
            if solid && !valid {
                l.inertial = Some(Inertial {
                    pose: Pose::identity(),
                    mass: 0.5,
                    inertia: Matrix3::identity() * 0.002,
                });
                no_mass.push(l.name.clone());
            }
            // Prefer a plain shape to a mesh that cannot be read.
            let unreadable = |s: &Shape| match &s.geometry {
                Geometry::Mesh { file, .. } => !file.is_file() || mesh::is_nested(file),
                _ => false,
            };
            if !l.collisions.is_empty() && l.visuals.iter().any(unreadable) {
                l.visuals.clear();
                simple += 1;
            }
            if l.visuals.is_empty() {
                l.visuals = l.collisions.clone();
            }
            if l.collisions.is_empty() {
                l.collisions = l.visuals.clone();
            }
            // A mesh that is still missing becomes a small box.
            for s in l.visuals.iter_mut().chain(l.collisions.iter_mut()) {
                if matches!(&s.geometry, Geometry::Mesh { file, .. } if !file.is_file()) {
                    s.geometry = Geometry::Box([0.05; 3]);
                    boxes += 1;
                }
            }
        }
        if boxes > 0 {
            warnings.push(format!(
                "{boxes} shapes have a 3D file that was not found. Small boxes stand in for them."
            ));
        }
        if simple > 0 {
            warnings.push(format!(
                "{simple} links have a 3D file that is missing or of an unsupported kind. They look simpler here."
            ));
        }
        // The base of an arm is bolted down, so its mass does not matter.
        let root = self.root().map(str::to_owned);
        no_mass.retain(|l| Some(l) != root.as_ref());
        if !no_mass.is_empty() {
            warnings.push(format!(
                "No mass given for {}. Using 0.5 kg.",
                no_mass.join(", ")
            ));
        }
        Ok(())
    }

    /// Writes `model.urdf` and `meshes/` into `folder`.
    pub fn write(&self, folder: &Path) -> anyhow::Result<()> {
        let xml = self.urdf(&mut MeshWriter::new(folder)?)?;
        std::fs::write(folder.join("model.urdf"), xml)?;
        Ok(())
    }

    pub(crate) fn urdf(&self, meshes: &mut MeshWriter) -> anyhow::Result<String> {
        let mut xml = format!(
            "<?xml version=\"1.0\"?>\n<robot name=\"{}\">\n",
            escape(&self.name)
        );
        for l in &self.links {
            writeln!(xml, "  <link name=\"{}\">", escape(&l.name))?;
            if let Some(i) = &l.inertial {
                let m = &i.inertia;
                writeln!(
                    xml,
                    "    <inertial>{}<mass value=\"{}\"/><inertia ixx=\"{}\" ixy=\"{}\" ixz=\"{}\" iyy=\"{}\" iyz=\"{}\" izz=\"{}\"/></inertial>",
                    origin(&i.pose),
                    i.mass,
                    m[(0, 0)],
                    m[(0, 1)],
                    m[(0, 2)],
                    m[(1, 1)],
                    m[(1, 2)],
                    m[(2, 2)],
                )?;
            }
            for (tag, shapes) in [("visual", &l.visuals), ("collision", &l.collisions)] {
                for s in shapes {
                    // A mesh file can hold several parts with their own colours.
                    for (geometry, color) in meshes.geometry(&s.geometry)? {
                        let [r, g, b, a] = s.color.or(color).unwrap_or(GREY);
                        let paint = if tag == "visual" {
                            format!(
                                "<material name=\"\"><color rgba=\"{r} {g} {b} {a}\"/></material>"
                            )
                        } else {
                            String::new()
                        };
                        writeln!(
                            xml,
                            "    <{tag}>{}<geometry>{geometry}</geometry>{paint}</{tag}>",
                            origin(&s.pose)
                        )?;
                    }
                }
            }
            writeln!(xml, "  </link>")?;
        }
        for j in &self.joints {
            let kind = match j.kind {
                JointKind::Fixed => "fixed",
                JointKind::Revolute => "revolute",
                JointKind::Continuous => "continuous",
                JointKind::Prismatic => "prismatic",
            };
            writeln!(
                xml,
                "  <joint name=\"{}\" type=\"{kind}\">{}<parent link=\"{}\"/><child link=\"{}\"/>",
                escape(&j.name),
                origin(&j.origin),
                escape(&j.parent),
                escape(&j.child)
            )?;
            if j.kind != JointKind::Fixed {
                let a = j.axis;
                writeln!(
                    xml,
                    "    <axis xyz=\"{} {} {}\"/><limit lower=\"{}\" upper=\"{}\" effort=\"{}\" velocity=\"{}\"/>",
                    a.x,
                    a.y,
                    a.z,
                    j.min,
                    j.max,
                    j.effort.unwrap_or(0.0),
                    j.speed.unwrap_or(1.0)
                )?;
            }
            writeln!(xml, "  </joint>")?;
        }
        xml.push_str("</robot>\n");
        Ok(xml)
    }
}

/// Writes the 3D files that a model needs, each one once.
pub(crate) struct MeshWriter {
    dir: PathBuf,
    done: HashMap<String, Vec<Painted>>,
    names: HashSet<String>,
}

/// The name of a file, and its colour if it has one.
pub(crate) type Painted = (String, Option<[f64; 4]>);

impl MeshWriter {
    pub fn new(folder: &Path) -> anyhow::Result<Self> {
        let dir = folder.join("meshes");
        std::fs::create_dir_all(&dir)?;
        Ok(Self {
            dir,
            done: HashMap::new(),
            names: HashSet::new(),
        })
    }

    /// A shape in URDF, and its colour.
    fn geometry(&mut self, g: &Geometry) -> anyhow::Result<Vec<Painted>> {
        let plain = match g {
            Geometry::Box([x, y, z]) => format!("<box size=\"{x} {y} {z}\"/>"),
            Geometry::Cylinder { radius, length } => {
                format!("<cylinder radius=\"{radius}\" length=\"{length}\"/>")
            }
            Geometry::Sphere(r) => format!("<sphere radius=\"{r}\"/>"),
            Geometry::Mesh { file, scale, pose } => {
                let files = self.files(file, *scale, pose)?.into_iter();
                let tag = |name: &str| format!("<mesh filename=\"meshes/{}.stl\"/>", escape(name));
                return Ok(files.map(|(name, color)| (tag(&name), color)).collect());
            }
        };
        Ok(vec![(plain, None)])
    }

    /// One STL file per colour. Returns their names without folder and ending.
    pub fn files(
        &mut self,
        file: &Path,
        scale: [f64; 3],
        pose: &Pose,
    ) -> anyhow::Result<Vec<Painted>> {
        let key = format!("{}{scale:?}{pose:?}", file.display());
        if let Some(done) = self.done.get(&key) {
            return Ok(done.clone());
        }
        let parts = mesh::load(file, scale, pose)
            .with_context(|| format!("cannot read the mesh {}", file.display()))?;
        if parts.is_empty() {
            bail!("the mesh {} is empty", file.display());
        }
        let stem = file
            .file_stem()
            .unwrap_or_default()
            .to_string_lossy()
            .replace(' ', "_");
        let mut out = Vec::new();
        for part in parts {
            let mut name = stem.clone();
            let mut n = 1;
            while !self.names.insert(name.to_lowercase()) {
                n += 1;
                name = format!("{stem}_{n}");
            }
            mesh::write_stl(&self.dir.join(format!("{name}.stl")), &part.triangles)?;
            out.push((name, part.color));
        }
        self.done.insert(key, out.clone());
        Ok(out)
    }
}

fn origin(p: &Pose) -> String {
    let t = p.translation.vector;
    let (r, pitch, y) = p.rotation.euler_angles();
    format!(
        "<origin xyz=\"{} {} {}\" rpy=\"{r} {pitch} {y}\"/>",
        t.x, t.y, t.z
    )
}

pub(crate) fn escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('"', "&quot;")
}

/// The limits and home position an imported arm gets in its robot file.
pub fn suggested_home(chain: &[&Joint]) -> Vec<f64> {
    chain
        .iter()
        .map(|j| match j.kind {
            JointKind::Continuous => 0.0,
            // The middle of the range keeps the most room to move.
            _ if j.min > 0.0 || j.max < 0.0 => (j.min + j.max) / 2.0,
            _ => 0.0,
        })
        .collect()
}
