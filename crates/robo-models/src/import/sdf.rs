//! Gazebo's SDF files: robots, and worlds with everything in them.

use super::world::{Thing, World};
use crate::Warnings;
use crate::model::{Geometry, Inertial, Joint, JointKind, Link, Model, Pose, Shape};
use anyhow::{Context, bail};
use nalgebra::{Matrix3, Quaternion, Translation3, UnitQuaternion, Vector3};
use roxmltree::{Document, Node};
use std::collections::{BTreeSet, HashMap, HashSet};
use std::path::{Path, PathBuf};

/// Reads the robot in the file, or the only model.
pub fn read(file: &Path, warnings: &mut Warnings) -> anyhow::Result<Model> {
    let text = tidy(&std::fs::read_to_string(file)?);
    let doc = Document::parse(&text)?;
    let root = doc.root_element();
    let node = child(root, "model")
        .or_else(|| {
            let models = || child(root, "world").into_iter().flat_map(|w| w.children());
            let mut robots = models().filter(|n| n.has_tag_name("model") && is_robot(*n));
            robots
                .next()
                .or_else(|| child(child(root, "world")?, "model"))
        })
        .context("the file describes no robot")?;
    let mut reader = Reader::default();
    let model = reader.model(node, folder(file), 0)?;
    reader.report(warnings);
    Ok(model.into_model(warnings))
}

pub fn read_world(file: &Path, warnings: &mut Warnings) -> anyhow::Result<World> {
    let text = tidy(&std::fs::read_to_string(file)?);
    let doc = Document::parse(&text)?;
    let root = doc.root_element();
    // A file with only one model is a scene with one object.
    let node = child(root, "world").unwrap_or(root);
    let mut world = World {
        name: node.attribute("name").unwrap_or("World").to_owned(),
        ..Default::default()
    };
    let mut reader = Reader::default();
    let mut frames = Frames::default();
    let mut loaded = Vec::new();
    for n in node.children() {
        let model = match n.tag_name().name() {
            "model" => Some(reader.model(n, folder(file), 0)?),
            "include" => reader.include(n, folder(file), 0)?,
            "frame" => {
                let to = attribute(n, "attached_to");
                frames.add(attribute(n, "name"), n, to);
                None
            }
            _ => None,
        };
        if let Some(m) = model {
            frames.0.insert(m.name.clone(), m.at.clone());
            loaded.push(m);
        }
    }
    reader.report(warnings);
    for m in loaded {
        let at = frames.find(&m.name)?;
        if m.robot && !m.fixed {
            world.robots.push((m.name.clone(), at));
            continue;
        }
        let mut shapes = Vec::new();
        for (link, pose) in &m.links {
            let color = link.visuals.iter().find_map(|s| s.color);
            let source = if link.collisions.is_empty() {
                &link.visuals
            } else {
                &link.collisions
            };
            shapes.extend(source.iter().map(|s| Shape {
                pose: at * pose * s.pose,
                geometry: s.geometry.clone(),
                color: s.color.or(color),
            }));
        }
        let mass = (m.links.iter())
            .filter_map(|(l, _)| l.inertial.as_ref())
            .map(|i| i.mass)
            .sum();
        world.things.push(Thing {
            mass: (!m.fixed).then_some(mass),
            shapes,
        });
    }
    Ok(world)
}

/// Robots have motors, which are plugins, or at least a few joints.
fn is_robot(model: Node) -> bool {
    const MOTORS: [&str; 7] = [
        "-drive",
        "-steering",
        "velocity-control",
        "multicopter",
        "joint-position",
        "joint-trajectory",
        "joint-controller",
    ];
    let motor = |n: Node| {
        let file = n
            .attribute("filename")
            .unwrap_or_default()
            .replace('_', "-");
        n.has_tag_name("plugin") && MOTORS.iter().any(|m| file.contains(m))
    };
    let moving =
        |n: &Node| n.has_tag_name("joint") && !matches!(n.attribute("type"), Some("fixed") | None);
    let mut all = model.descendants();
    !text(model, "static").is_some_and(truth)
        && (all.any(motor) || model.descendants().filter(moving).count() >= 2)
}

/// Gazebo accepts some files that are not quite XML.
fn tidy(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some((before, after)) = rest.split_once("<!--") {
        out += before;
        rest = after.split_once("-->").map_or("", |(_, r)| r);
    }
    out += rest;
    // Prefixes that nobody declared, such as `gz:`.
    for _ in 0..8 {
        let Err(roxmltree::Error::UnknownNamespace(prefix, _)) = Document::parse(&out) else {
            break;
        };
        let Some(at) = out.find("<sdf") else { break };
        out.insert_str(at + 4, &format!(" xmlns:{prefix}=\"{prefix}\""));
    }
    out
}

/// A pose, and the name of the frame that it is relative to.
type Relative = (Option<String>, Pose);

/// SDF places everything relative to something else with a name.
#[derive(Default)]
struct Frames(HashMap<String, Relative>);

impl Frames {
    fn add(&mut self, name: Option<String>, node: Node, default: Option<String>) {
        if let Some(name) = name {
            self.0.insert(name, relative(node, default));
        }
    }

    fn resolve(&self, (to, pose): &Relative) -> anyhow::Result<Pose> {
        let mut pose = *pose;
        let mut to = to.as_deref();
        for _ in 0..=self.0.len() {
            match to {
                None | Some("" | "__model__" | "world") => return Ok(pose),
                Some(name) => {
                    let (next, at) = (self.0.get(name))
                        .with_context(|| format!("the frame '{name}' does not exist"))?;
                    pose = at * pose;
                    to = next.as_deref();
                }
            }
        }
        bail!("frames refer to each other in a circle")
    }

    fn find(&self, name: &str) -> anyhow::Result<Pose> {
        self.resolve(&(Some(name.to_owned()), Pose::identity()))
    }
}

struct Loaded {
    name: String,
    at: Relative,
    fixed: bool,
    robot: bool,
    /// With their poses in the model.
    links: Vec<(Link, Pose)>,
    /// `origin` is the pose in the model.
    joints: Vec<Joint>,
}

#[derive(Default)]
struct Reader {
    missing: BTreeSet<String>,
    unknown: BTreeSet<String>,
}

impl Reader {
    fn report(self, warnings: &mut Warnings) {
        let list = |names: BTreeSet<String>| names.into_iter().collect::<Vec<_>>().join(", ");
        if !self.missing.is_empty() {
            warnings.push(format!(
                "Not found, so it is missing here: {}. Put it beside the file, or name its folder in GZ_SIM_RESOURCE_PATH.",
                list(self.missing)
            ));
        }
        if !self.unknown.is_empty() {
            warnings.push(format!(
                "Left out, because unsupported: {}.",
                list(self.unknown)
            ));
        }
    }

    fn include(&mut self, n: Node, dir: &Path, depth: usize) -> anyhow::Result<Option<Loaded>> {
        let uri = text(n, "uri").context("an <include> has no <uri>")?;
        let Some(file) = find(uri, dir).and_then(|f| model_file(&f)) else {
            // Every scene here has light and a floor.
            let name = uri.rsplit('/').next().unwrap_or(uri).to_lowercase();
            if !matches!(name.as_str(), "sun" | "ground plane" | "ground_plane") {
                self.missing.insert(uri.to_owned());
            }
            return Ok(None);
        };
        anyhow::ensure!(depth < 10, "files include each other in a circle");
        let source = tidy(&std::fs::read_to_string(&file)?);
        let doc = Document::parse(&source).with_context(|| format!("in {}", file.display()))?;
        let model = child(doc.root_element(), "model")
            .with_context(|| format!("{} has no model", file.display()))?;
        let mut m = (self.model(model, folder(&file), depth + 1))
            .with_context(|| format!("in {}", file.display()))?;
        if let Some(name) = text(n, "name") {
            m.name = name.to_owned();
        }
        if child(n, "pose").is_some() {
            m.at = relative(n, None);
        }
        if let Some(fixed) = text(n, "static") {
            m.fixed = truth(fixed);
        }
        Ok(Some(m))
    }

    fn model(&mut self, node: Node, dir: &Path, depth: usize) -> anyhow::Result<Loaded> {
        let mut frames = Frames::default();
        let mut nested = Vec::new();
        for n in node.children() {
            let name = attribute(n, "name");
            match n.tag_name().name() {
                "link" => frames.add(name, n, None),
                "joint" => frames.add(name, n, text(n, "child").map(str::to_owned)),
                "frame" => frames.add(name, n, attribute(n, "attached_to")),
                "model" => nested.push(self.model(n, dir, depth)?),
                "include" => nested.extend(self.include(n, dir, depth)?),
                _ => {}
            }
        }
        let mut out = Loaded {
            name: attribute(node, "name").unwrap_or_else(|| "model".into()),
            at: relative(node, None),
            fixed: text(node, "static").is_some_and(truth),
            robot: is_robot(node),
            links: Vec::new(),
            joints: Vec::new(),
        };
        for m in &nested {
            frames.0.insert(m.name.clone(), m.at.clone());
            for (l, pose) in &m.links {
                let name = format!("{}::{}", m.name, l.name);
                frames.0.insert(name, (Some(m.name.clone()), *pose));
            }
        }
        for m in nested {
            out.robot |= m.robot;
            let at = frames.find(&m.name)?;
            let full = |name: &str| match name {
                "world" => name.to_owned(),
                _ => format!("{}::{name}", m.name),
            };
            for (mut l, pose) in m.links {
                l.name = full(&l.name);
                out.links.push((l, at * pose));
            }
            for mut j in m.joints {
                j.name = full(&j.name);
                j.parent = full(&j.parent);
                j.child = full(&j.child);
                j.origin = at * j.origin;
                out.joints.push(j);
            }
        }
        for n in node.children() {
            match n.tag_name().name() {
                "link" => {
                    let link = self.link(n, dir)?;
                    let at = frames.find(&link.name)?;
                    out.links.push((link, at));
                }
                "joint" => out.joints.push(self.joint(n, &frames)?),
                _ => {}
            }
        }
        Ok(out)
    }

    fn link(&mut self, n: Node, dir: &Path) -> anyhow::Result<Link> {
        let mut link = Link {
            name: attribute(n, "name").context("a link has no name")?,
            ..Default::default()
        };
        if let Some(i) = child(n, "inertial") {
            let value = |tag| child(i, "inertia").and_then(|m| number(m, tag));
            let d = |tag| value(tag).unwrap_or(1.0);
            let o = |tag| value(tag).unwrap_or(0.0);
            let [xy, xz, yz] = ["ixy", "ixz", "iyz"].map(o);
            link.inertial = Some(Inertial {
                pose: pose_of(i),
                mass: number(i, "mass").unwrap_or(1.0),
                inertia: Matrix3::new(d("ixx"), xy, xz, xy, d("iyy"), yz, xz, yz, d("izz")),
            });
        }
        for (tag, list) in [
            ("visual", &mut link.visuals),
            ("collision", &mut link.collisions),
        ] {
            for s in n.children().filter(|c| c.has_tag_name(tag)) {
                let Some(g) = child(s, "geometry") else {
                    continue;
                };
                let Some(geometry) = self.geometry(g, dir)? else {
                    continue;
                };
                let color = child(s, "material")
                    .and_then(|m| text(m, "diffuse").or_else(|| text(m, "ambient")))
                    .map(numbers)
                    .filter(|c| c.len() >= 3)
                    .map(|c| [c[0], c[1], c[2], c.get(3).copied().unwrap_or(1.0)]);
                list.push(Shape {
                    pose: pose_of(s),
                    geometry,
                    color,
                });
            }
        }
        Ok(link)
    }

    fn geometry(&mut self, g: Node, dir: &Path) -> anyhow::Result<Option<Geometry>> {
        let Some(n) = g.children().find(Node::is_element) else {
            return Ok(None);
        };
        // The format's own default is 1.
        let size = |tag| number(n, tag).unwrap_or(1.0);
        Ok(Some(match n.tag_name().name() {
            "box" => Geometry::Box(three(text(n, "size")).unwrap_or([1.0; 3])),
            "cylinder" | "cone" => Geometry::Cylinder {
                radius: size("radius"),
                length: size("length"),
            },
            "capsule" => {
                let radius = size("radius");
                Geometry::Cylinder {
                    radius,
                    length: size("length") + 2.0 * radius,
                }
            }
            "sphere" => Geometry::Sphere(size("radius")),
            "ellipsoid" => {
                let radii = three(text(n, "radii")).unwrap_or([1.0; 3]);
                Geometry::Sphere(radii.into_iter().fold(0.0, f64::max))
            }
            "mesh" => {
                let uri = text(n, "uri").context("a mesh has no <uri>")?;
                match find(uri, dir).filter(|f| f.is_file()) {
                    Some(file) => Geometry::Mesh {
                        file,
                        scale: three(text(n, "scale")).unwrap_or([1.0; 3]),
                        pose: Pose::identity(),
                    },
                    None => {
                        self.missing.insert(uri.to_owned());
                        return Ok(None);
                    }
                }
            }
            // The floor is always there.
            "plane" | "empty" => return Ok(None),
            other => {
                self.unknown.insert(other.to_owned());
                return Ok(None);
            }
        }))
    }

    fn joint(&mut self, n: Node, frames: &Frames) -> anyhow::Result<Joint> {
        let name = attribute(n, "name").context("a joint has no name")?;
        let end = |tag| {
            text(n, tag)
                .map(str::to_owned)
                .with_context(|| format!("the joint '{name}' has no {tag}"))
        };
        let (parent, child_link) = (end("parent")?, end("child")?);
        let origin = frames.find(&name)?;
        let axis = child(n, "axis");
        let limit = axis.and_then(|a| child(a, "limit"));
        let value = |tag| limit.and_then(|l| number(l, tag));
        let (min, max) = (
            value("lower").unwrap_or(f64::NEG_INFINITY),
            value("upper").unwrap_or(f64::INFINITY),
        );
        let endless = min < -1e3 || max > 1e3;
        let kind = match n.attribute("type").unwrap_or("fixed") {
            "fixed" => JointKind::Fixed,
            "prismatic" => JointKind::Prismatic,
            "revolute" if !endless => JointKind::Revolute,
            "revolute" | "continuous" => JointKind::Continuous,
            other => {
                self.unknown.insert(format!("{other} joint"));
                JointKind::Fixed
            }
        };
        let mut direction = Vector3::z();
        if let Some(a) = axis {
            let xyz = child(a, "xyz");
            if let Some([x, y, z]) = three(xyz.and_then(|n| n.text())) {
                direction = Vector3::new(x, y, z);
            }
            let old = text(a, "use_parent_model_frame").is_some_and(truth);
            let frame = xyz.and_then(|n| n.attribute("expressed_in"));
            if old || frame.is_some() {
                let seen = match frame {
                    Some(f) if f != "__model__" && !f.is_empty() => frames.find(f)?.rotation,
                    _ => UnitQuaternion::identity(),
                };
                direction = origin.rotation.inverse() * (seen * direction);
            }
        }
        let endless = endless || !matches!(kind, JointKind::Revolute | JointKind::Prismatic);
        Ok(Joint {
            name,
            kind,
            parent,
            child: child_link,
            origin,
            axis: direction,
            min: if endless { -1.0 } else { min },
            max: if endless { 1.0 } else { max },
            speed: value("velocity").filter(|v| (0.0..1e3).contains(v)),
            effort: value("effort").filter(|v| (0.0..1e6).contains(v)),
        })
    }
}

impl Loaded {
    /// In a `Model`, as in URDF, every link's origin is its joint.
    fn into_model(self, warnings: &mut Warnings) -> Model {
        let mut at: HashMap<String, Pose> = HashMap::new();
        for (l, pose) in &self.links {
            at.insert(l.name.clone(), *pose);
        }
        let mut model = Model {
            name: self.name,
            ..Default::default()
        };
        if self.joints.iter().any(|j| j.parent == "world") {
            at.insert("world".into(), Pose::identity());
            model.links.push(Link {
                name: "world".into(),
                ..Default::default()
            });
        }
        let places = at.clone();
        for j in &self.joints {
            at.insert(j.child.clone(), j.origin);
        }
        for (mut l, pose) in self.links {
            let to = at[&l.name].inverse() * pose;
            for s in l.visuals.iter_mut().chain(&mut l.collisions) {
                s.pose = to * s.pose;
            }
            if let Some(i) = &mut l.inertial {
                i.pose = to * i.pose;
            }
            model.links.push(l);
        }
        for mut j in self.joints {
            if let Some(parent) = at.get(&j.parent) {
                j.origin = parent.inverse() * j.origin;
            }
            model.joints.push(j);
        }
        // Some models are several parts without joints between them.
        let children: HashSet<&str> = model.joints.iter().map(|j| j.child.as_str()).collect();
        let roots: Vec<String> = (model.links.iter())
            .map(|l| l.name.clone())
            .filter(|l| !children.contains(l.as_str()))
            .collect();
        if roots.len() > 1 {
            warnings.push("Parts without a joint between them are now fixed together.".into());
            for r in &roots[1..] {
                model.joints.push(Joint {
                    name: format!("{r}_fixed"),
                    kind: JointKind::Fixed,
                    parent: roots[0].clone(),
                    child: r.clone(),
                    origin: places[&roots[0]].inverse() * places[r],
                    axis: Vector3::z(),
                    min: 0.0,
                    max: 0.0,
                    speed: None,
                    effort: None,
                });
            }
        }
        model
    }
}

fn folder(file: &Path) -> &Path {
    file.parent().unwrap_or(Path::new("."))
}

fn child<'a, 'i>(n: Node<'a, 'i>, tag: &str) -> Option<Node<'a, 'i>> {
    n.children().find(|c| c.has_tag_name(tag))
}

fn text<'a>(n: Node<'a, '_>, tag: &str) -> Option<&'a str> {
    Some(child(n, tag)?.text()?.trim())
}

fn attribute(n: Node, name: &str) -> Option<String> {
    n.attribute(name).map(str::to_owned)
}

fn number(n: Node, tag: &str) -> Option<f64> {
    text(n, tag)?.parse().ok()
}

fn numbers(s: &str) -> Vec<f64> {
    s.split_whitespace()
        .filter_map(|v| v.parse().ok())
        .collect()
}

fn three(s: Option<&str>) -> Option<[f64; 3]> {
    numbers(s?).try_into().ok()
}

fn truth(s: &str) -> bool {
    matches!(s, "true" | "1")
}

fn relative(n: Node, default: Option<String>) -> Relative {
    let to = child(n, "pose").and_then(|p| attribute(p, "relative_to"));
    (to.filter(|t| !t.is_empty()).or(default), pose_of(n))
}

fn pose_of(n: Node) -> Pose {
    let Some(p) = child(n, "pose") else {
        return Pose::identity();
    };
    let v = numbers(p.text().unwrap_or_default());
    let get = |i: usize| v.get(i).copied().unwrap_or(0.0);
    let rotation = if p.attribute("rotation_format") == Some("quat_xyzw") {
        let q = Quaternion::new(get(6), get(3), get(4), get(5));
        UnitQuaternion::try_new(q, 1e-9).unwrap_or_default()
    } else {
        let unit = if p.attribute("degrees").is_some_and(truth) {
            std::f64::consts::PI / 180.0
        } else {
            1.0
        };
        UnitQuaternion::from_euler_angles(get(3) * unit, get(4) * unit, get(5) * unit)
    };
    Pose::from_parts(Translation3::new(get(0), get(1), get(2)), rotation)
}

/// Where Gazebo would look for a file or a model's folder.
fn find(uri: &str, dir: &Path) -> Option<PathBuf> {
    let home = std::env::home_dir().unwrap_or_default();
    if let Some(rest) = uri.split_once("://").filter(|(s, _)| s.starts_with("http")) {
        // Models that Gazebo has downloaded before.
        let parts: Vec<String> = rest.1.split('/').map(str::to_lowercase).collect();
        let at = parts.iter().position(|p| p == "models")?;
        let (owner, name) = (parts.get(at.checked_sub(1)?)?, parts.get(at + 1)?);
        let name = name.replace("%20", " ");
        return [".gz", ".ignition"].iter().find_map(|base| {
            let all = home.join(base).join("fuel").join(&parts[0]);
            let versions = std::fs::read_dir(all.join(owner).join("models").join(&name)).ok()?;
            versions.flatten().map(|v| v.path()).max()
        });
    }
    let direct = uri.strip_prefix("file://").unwrap_or(uri);
    let inside = (uri.strip_prefix("model://"))
        .or_else(|| uri.strip_prefix("package://"))
        .map(|p| p.trim_start_matches('/'));
    let Some(inside) = inside else {
        return Some(dir.join(direct)).filter(|p| p.exists());
    };
    let mut places: Vec<PathBuf> = Vec::new();
    for d in dir.ancestors().take(5) {
        places.push(d.to_owned());
        places.push(d.join("models"));
    }
    for name in [
        "GZ_SIM_RESOURCE_PATH",
        "IGN_GAZEBO_RESOURCE_PATH",
        "GAZEBO_MODEL_PATH",
    ] {
        if let Some(value) = std::env::var_os(name) {
            places.extend(std::env::split_paths(&value));
        }
    }
    places.push(home.join(".gazebo/models"));
    (places.iter().map(|p| p.join(inside))).find(|p| p.exists())
}

/// A model's folder says in model.config which file is the newest.
fn model_file(path: &Path) -> Option<PathBuf> {
    if path.is_file() {
        return Some(path.to_owned());
    }
    let named = std::fs::read_to_string(path.join("model.config"))
        .ok()
        .and_then(|config| {
            let doc = Document::parse(&config).ok()?;
            let mut names = doc.root_element().children();
            let newest = names.rfind(|n| n.has_tag_name("sdf"))?;
            Some(path.join(newest.text()?.trim()))
        });
    (named.into_iter())
        .chain([path.join("model.sdf")])
        .find(|f| f.is_file())
}
