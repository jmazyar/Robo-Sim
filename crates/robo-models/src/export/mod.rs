//! Writes a robot and a scene for other simulators.

mod gazebo;
mod isaac;
mod mujoco;

use crate::model::{Geometry, Inertial, Joint, JointKind, Link, MeshWriter, Model, Pose, Shape};
use crate::{Warnings, read};
use anyhow::{Context, ensure};
use nalgebra::{Matrix3, Translation3, UnitQuaternion, Vector3};
use robo_msgs::{Arm, Drive, Drone, Mobile, RobotConfig, RobotKind, Skin};
use robo_sim::scene::Scene;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};
use std::fs;
use std::path::Path;

#[derive(Clone, Copy, Debug, PartialEq, Eq, clap::ValueEnum)]
pub enum Format {
    /// An SDF world for Gazebo
    Gazebo,
    /// An MJCF file for MuJoCo
    Mujoco,
    /// A USD scene and a script for NVIDIA Isaac Sim, driven over ROS 2
    Isaac,
    /// URDF files for PyBullet, RViz, Webots, Isaac Sim and others
    Urdf,
}

impl Format {
    pub const ALL: [Format; 4] = [Self::Gazebo, Self::Mujoco, Self::Isaac, Self::Urdf];

    pub fn name(self) -> &'static str {
        match self {
            Format::Gazebo => "Gazebo",
            Format::Mujoco => "MuJoCo",
            Format::Isaac => "Isaac Sim",
            Format::Urdf => "URDF",
        }
    }
}

/// What all formats are made from.
struct Export<'a> {
    cfg: &'a RobotConfig,
    /// In plain letters.
    name: String,
    scene: String,
    /// The base is on the floor below the robot, or a drone's centre.
    robot: Model,
    /// Where the base starts.
    start: Pose,
    /// How it stands or is folded at the start.
    home: BTreeMap<String, f64>,
    /// The link of its laser scanner.
    laser: Option<String>,
    /// The arm that a wheeled or legged robot carries.
    carried: Option<Carried>,
    floor: [f64; 2],
    things: Vec<Object>,
}

/// An object of the scene.
struct Object {
    name: String,
    pose: Pose,
    geometry: Geometry,
    /// None: the colours of its model file, in formats that read them.
    color: Option<[f64; 4]>,
    mass: Option<f64>,
}

/// Writes everything into the new folder `to`.
pub fn export(
    robot: &RobotConfig,
    scene: &Scene,
    format: Format,
    to: &Path,
) -> anyhow::Result<Warnings> {
    ensure!(!to.exists(), "{} exists already", to.display());
    let mut warnings = Warnings::new();
    let export = Export::new(robot, scene, &mut warnings)?;
    warnings.extend(export.carried_note(format).map(String::from));
    fs::create_dir_all(to).with_context(|| format!("cannot write to {}", to.display()))?;
    let result = (|| {
        let mut meshes = MeshWriter::new(to)?;
        let about = match format {
            Format::Gazebo => {
                fs::write(to.join("world.sdf"), export.gazebo(&mut meshes)?)?;
                export.about_gazebo()
            }
            Format::Mujoco => {
                fs::write(to.join("scene.xml"), export.mujoco(&mut meshes)?)?;
                if export.things.iter().any(|t| t.is_mesh()) {
                    warnings.push("MuJoCo fills hollows in 3D models when it looks for contacts. Rooms inside of one are closed there.".into());
                }
                about_mujoco()
            }
            Format::Isaac => {
                export.isaac(to, &mut meshes)?;
                export.about_isaac()
            }
            Format::Urdf => {
                fs::write(to.join("robot.urdf"), export.robot.urdf(&mut meshes)?)?;
                fs::write(
                    to.join("scene.urdf"),
                    export.scene_model().urdf(&mut meshes)?,
                )?;
                export.about_urdf()
            }
        };
        let notes: String = warnings.iter().map(|w| format!("- {w}\n")).collect();
        let title = format!("{} in '{}', from Robo-Sim", robot.name, scene.name);
        fs::write(
            to.join("README.txt"),
            format!("{title}\n\n{about}\n{notes}"),
        )?;
        Ok(())
    })();
    if let Err(e) = result {
        let _ = fs::remove_dir_all(to);
        return Err(e);
    }
    Ok(warnings)
}

impl<'a> Export<'a> {
    fn new(cfg: &'a RobotConfig, scene: &Scene, warnings: &mut Warnings) -> anyhow::Result<Self> {
        let Built {
            model: robot,
            home,
            laser,
            carried,
        } = robot(cfg)?;
        let [x, y, heading] = scene.start_radians().map(f64::from);
        let mut start = at([x, y, 0.0], heading);
        if let RobotKind::Drone(_) = cfg.kind {
            // Standing on its feet.
            let bottom = robot.bounds_of(|l| &l.collisions)?.0[2];
            start.translation.z = -bottom + 0.002;
        }
        let mut things = Vec::new();
        let mut moving = 0;
        for (i, b) in scene.boxes.iter().enumerate() {
            moving += usize::from(b.walk_to.is_some());
            let mut pose = at(b.pos.map(f64::from), b.yaw.to_radians().into());
            // A ramp.
            let pitch = f64::from(b.pitch.to_radians());
            pose.rotation *= UnitQuaternion::from_euler_angles(0.0, pitch, 0.0);
            things.push(Object {
                name: format!("box_{}", i + 1),
                pose,
                geometry: Geometry::Box(b.size.map(f64::from)),
                color: Some(color(b.color)),
                mass: b.mass.map(f64::from).filter(|_| b.walk_to.is_none()),
            });
        }
        for (i, c) in scene.cylinders.iter().enumerate() {
            moving += usize::from(c.walk_to.is_some());
            things.push(Object {
                name: format!("cylinder_{}", i + 1),
                pose: at(c.pos.map(f64::from), 0.0),
                geometry: Geometry::Cylinder {
                    radius: c.radius.into(),
                    length: c.height.into(),
                },
                color: Some(color(c.color)),
                mass: c.mass.map(f64::from).filter(|_| c.walk_to.is_none()),
            });
        }
        for (i, m) in scene.meshes.iter().enumerate() {
            things.push(Object {
                name: format!("model_{}", i + 1),
                pose: at(m.pos.map(f64::from), m.yaw.to_radians().into()),
                geometry: Geometry::Mesh {
                    file: m.file.clone(),
                    scale: [m.scale.into(); 3],
                    // A model whose up is y is stood up.
                    pose: match m.y_up {
                        true => Pose::rotation(Vector3::x() * FRAC_PI_2),
                        false => Pose::identity(),
                    },
                },
                color: m.color.map(|c| color(Some(c))),
                mass: None,
            });
        }
        if moving > 0 {
            warnings.push(format!("Moving objects stand still there: {moving}."));
        }
        Ok(Self {
            cfg,
            name: crate::library::file_id(&cfg.name)?,
            scene: scene.name.clone(),
            robot,
            start,
            home,
            laser,
            carried,
            floor: scene.floor.map(f64::from),
            things,
        })
    }

    fn is_arm(&self) -> bool {
        matches!(self.cfg.kind, RobotKind::Arm(_))
    }

    /// Whether a link is part of an arm: an arm robot's, or the arm that a
    /// robot carries.
    fn in_arm(&self, link: &str) -> bool {
        let carried = self.carried.as_ref();
        self.is_arm() || carried.is_some_and(|c| c.links.values().any(|l| l == link))
    }

    /// Whether a joint is one of an arm's, its gripper's included.
    fn moves_arm(&self, joint: &str) -> bool {
        let carried = self.carried.as_ref();
        self.is_arm() || carried.is_some_and(|c| c.moving.contains(joint))
    }

    /// What a format leaves out of the arm that a robot carries.
    fn carried_note(&self, format: Format) -> Option<&'static str> {
        self.carried.as_ref()?;
        let on_arm = self.cfg.lidar().is_some_and(|l| l.on.is_some());
        match format {
            Format::Gazebo => Some(STILL_ARM),
            Format::Isaac if on_arm => Some(LASER_AT_HOME),
            _ => None,
        }
    }

    /// All objects of the scene as one robot without joints.
    fn scene_model(&self) -> Model {
        let mut link = Link {
            name: "scene".into(),
            ..Default::default()
        };
        let [x, y] = self.floor;
        link.visuals.push(Shape {
            pose: at([0.0, 0.0, -0.05], 0.0),
            geometry: Geometry::Box([x, y, 0.1]),
            color: Some(FLOOR),
        });
        link.visuals.extend(self.things.iter().map(|t| Shape {
            pose: t.pose,
            geometry: t.geometry.clone(),
            color: Some(t.color.unwrap_or(GREY)),
        }));
        link.collisions = link.visuals.clone();
        Model {
            name: "scene".into(),
            links: vec![link],
            joints: Vec::new(),
        }
    }

    fn about_urdf(&self) -> String {
        let t = self.start.translation;
        let heading = self.start.rotation.euler_angles().2;
        let joints: String = (self.home.iter())
            .map(|(name, q)| format!("  {name}: {q}\n"))
            .collect();
        format!(
            "robot.urdf is the robot and scene.urdf everything around it, as one fixed\n\
             object. Load both. Nearly every simulator can read or import URDF.\n\n\
             PyBullet:\n  \
             p.loadURDF(\"scene.urdf\", useFixedBase=True)\n  \
             p.loadURDF(\"robot.urdf\", [{:.3}, {:.3}, {:.3}], p.getQuaternionFromEuler([0, 0, {heading:.3}]){})\n\n\
             URDF has no place for the start and the joint positions there:\n{joints}",
            t.x,
            t.y,
            t.z,
            if self.is_arm() {
                ", useFixedBase=True"
            } else {
                ""
            },
        )
    }
}

impl Object {
    fn is_mesh(&self) -> bool {
        matches!(self.geometry, Geometry::Mesh { .. })
    }

    fn inertia(&self, mass: f64) -> [f64; 3] {
        let size = match self.geometry {
            Geometry::Box(size) => size,
            Geometry::Cylinder { radius, length } => [1.73 * radius, 1.73 * radius, length],
            _ => [0.3; 3],
        };
        box_inertia(mass, size)
    }
}

fn about_mujoco() -> String {
    "Open scene.xml in MuJoCo:\n  python -m mujoco.viewer --mjcf=scene.xml\n\n\
     Load the keyframe 'home' to start from the right posture. Arms and legs hold\n\
     their joint positions, wheels turn with a given speed (rad/s), and the rotors\n\
     of a drone give a thrust (N). Robots with omni wheels are pushed (N, Nm).\n\
     Walking robots need a controller to keep their balance. The robot does not collide with itself.\n"
        .into()
}

const STILL_ARM: &str =
    "Gazebo moves the robot as one body, so its arm stays at home there and does not move.";

const LASER_AT_HOME: &str =
    "Isaac Sim measures with the laser scanner on the arm from where it is at home.";

const FLOOR: [f64; 4] = [0.32, 0.34, 0.37, 1.0];
const GREY: [f64; 4] = [0.62, 0.64, 0.68, 1.0];
const BODY: [f64; 4] = [0.93, 0.55, 0.15, 1.0];
const DARK: [f64; 4] = [0.12, 0.13, 0.15, 1.0];
const LIGHT: [f64; 4] = [0.85, 0.87, 0.90, 1.0];

fn color(c: Option<[f32; 3]>) -> [f64; 4] {
    c.map_or(GREY, |c| {
        let [r, g, b] = c.map(|v| f64::from((v * 1000.0).round()) / 1000.0);
        [r, g, b, 1.0]
    })
}

fn at(p: [f64; 3], yaw: f64) -> Pose {
    Pose::from_parts(
        Translation3::from(p),
        UnitQuaternion::from_euler_angles(0.0, 0.0, yaw),
    )
}

fn box_inertia(mass: f64, [x, y, z]: [f64; 3]) -> [f64; 3] {
    let part = |a: f64, b: f64| (mass / 12.0 * (a * a + b * b)).max(1e-6);
    [part(y, z), part(x, z), part(x, y)]
}

/// Numbers for a file, without noise in the last digits.
fn list(v: &[f64]) -> String {
    let short = |v: &f64| ((v * 1e9).round() / 1e9 + 0.0).to_string();
    v.iter().map(short).collect::<Vec<_>>().join(" ")
}

fn fixed(name: &str, parent: &str, child: &str, origin: Pose) -> Joint {
    Joint {
        name: name.into(),
        kind: JointKind::Fixed,
        parent: parent.into(),
        child: child.into(),
        origin,
        axis: Vector3::z(),
        min: 0.0,
        max: 0.0,
        speed: None,
        effort: None,
    }
}

/// The complete model of a robot, as [`robot`] makes it.
struct Built {
    model: Model,
    /// The joint positions at the start.
    home: BTreeMap<String, f64>,
    laser: Option<String>,
    carried: Option<Carried>,
}

/// The arm that a wheeled or legged robot carries, in the robot's model.
struct Carried {
    /// The new name of each of its links: with `arm_` in front if the body
    /// has a link of that name already.
    links: BTreeMap<String, String>,
    /// Its moving joints, also its gripper's, as named in the model.
    moving: BTreeSet<String>,
    /// From its base to its tool, as named in the model.
    joints: Vec<String>,
    /// Its gripper's joints, as named in the model.
    gripper: Vec<String>,
    /// Its tool link, as named in the model, and its tool point on it.
    tool_link: String,
    tool: Pose,
}

impl Carried {
    /// The link that a sensor with this `on` is fixed to, and where on it
    /// the sensor sits.
    fn place(&self, on: &str, position: [f64; 3]) -> anyhow::Result<(String, Pose)> {
        let here = at(position, 0.0);
        if on == "tool" {
            return Ok((self.tool_link.clone(), self.tool * here));
        }
        let names: Vec<&str> = self.links.keys().map(String::as_str).collect();
        let link = (self.links.get(on)).with_context(|| {
            format!(
                "a sensor is on '{on}', which is not a link of the arm. Its links: {}",
                names.join(", ")
            )
        })?;
        Ok((link.clone(), here))
    }
}

/// New names for the links or joints of the arm, `own`: each keeps its name,
/// unless the body has one of that name, in `body`. Then it gets `arm_` in
/// front, and as many `_` after as it takes to be a name that neither has.
fn fresh(own: Vec<String>, body: &BTreeSet<String>) -> BTreeMap<String, String> {
    let mut taken: BTreeSet<String> = body.iter().chain(&own).cloned().collect();
    let mut names = BTreeMap::new();
    for name in own {
        let mut new = name.clone();
        if body.contains(&name) {
            new = format!("arm_{name}");
            while taken.contains(&new) {
                new.push('_');
            }
            taken.insert(new.clone());
        }
        names.insert(name, new);
    }
    names
}

/// Fixes the arm of `arm` on `body`, at the link `base`, with a fixed joint
/// at `mount` and `mount_yaw`.
fn carry(body: &mut Model, base: &str, arm: &Arm, model: Model) -> anyhow::Result<Carried> {
    let Model { links, joints, .. } = model;
    // Only names that the body has already are changed.
    let body_links: BTreeSet<String> = body.links.iter().map(|l| l.name.clone()).collect();
    let own_links: Vec<String> = links.iter().map(|l| l.name.clone()).collect();
    let renamed = fresh(own_links, &body_links);
    let mut taken: BTreeSet<String> = body.joints.iter().map(|j| j.name.clone()).collect();
    let own_joints: Vec<String> = joints.iter().map(|j| j.name.clone()).collect();
    let joint_names = fresh(own_joints, &taken);
    taken.extend(joint_names.values().cloned());
    let arm_model = Model {
        name: String::new(),
        links,
        joints,
    };
    let root = arm_model.root().context("the arm's model has no root")?;
    let root = renamed[root].clone();
    let new = |name: &String| {
        let found = joint_names.get(name);
        found.cloned().unwrap_or_else(|| name.clone())
    };
    let chain: Vec<String> = (arm_model.chain(&arm.tool_link).into_iter())
        .map(|j| new(&j.name))
        .collect();
    ensure!(
        !chain.is_empty(),
        "the arm's URDF has no moving joints that lead to '{}'",
        arm.tool_link
    );
    let gripper = (arm.gripper.iter()).flat_map(|g| g.joints.iter().map(new));
    let Model { links, joints, .. } = arm_model;
    let moving = (joints.iter())
        .filter(|j| j.kind != JointKind::Fixed)
        .map(|j| new(&j.name))
        .collect();
    let mount = at(arm.mount, arm.mount_yaw.to_radians());
    let mut name = String::from("arm_mount");
    while taken.contains(&name) {
        name.push('_');
    }
    let joint = fixed(&name, base, &root, mount);
    body.joints.push(joint);
    for mut l in links {
        l.name = renamed[&l.name].clone();
        body.links.push(l);
    }
    for mut j in joints {
        j.name = new(&j.name);
        j.parent = renamed[&j.parent].clone();
        j.child = renamed[&j.child].clone();
        body.joints.push(j);
    }
    let [roll, pitch, yaw] = arm.tool_rotation;
    let tool_link = (renamed.get(&arm.tool_link)).context("the arm has no tool link")?;
    Ok(Carried {
        tool_link: tool_link.clone(),
        tool: Pose::from_parts(
            Translation3::from(arm.tool_offset),
            UnitQuaternion::from_euler_angles(roll, pitch, yaw),
        ),
        links: renamed,
        moving,
        joints: chain,
        gripper: gripper.collect(),
    })
}

/// The complete model of a robot, and its joint positions at the start.
fn robot(cfg: &RobotConfig) -> anyhow::Result<Built> {
    let load = |file: &Path| {
        let folder = file.parent().unwrap_or(Path::new("."));
        read(file, folder, None).map(|(model, _)| model)
    };
    let (skin, base) = match &cfg.kind {
        RobotKind::Arm(a) => {
            let model = load(&a.urdf)?;
            let chain = model.chain(&a.tool_link);
            let home = (chain.iter().zip(&a.home))
                .map(|(j, q)| (j.name.clone(), *q))
                .collect();
            return Ok(Built {
                model,
                home,
                laser: None,
                carried: None,
            });
        }
        RobotKind::Mobile(m) => (&m.skin, "base_footprint"),
        RobotKind::Legged(l) => (&l.skin, "base_footprint"),
        RobotKind::Drone(d) => (&d.skin, "base"),
    };
    let Skin {
        model,
        origin,
        pose,
    } = skin;
    let mut model = match (model, &cfg.kind) {
        (Some(file), _) => load(file)?,
        (None, RobotKind::Mobile(m)) => wheels(m),
        (None, RobotKind::Drone(d)) => quadcopter(d),
        (None, RobotKind::Legged(l)) => {
            let middle = at([0.0, 0.0, l.size[2] / 2.0], 0.0);
            let mut link = solid("body", l.mass, l.size);
            link.inertial = link.inertial.map(|i| Inertial { pose: middle, ..i });
            paint(&mut link, middle, Geometry::Box(l.size), BODY, true);
            Model {
                name: cfg.name.clone(),
                links: vec![link],
                joints: Vec::new(),
            }
        }
        (None, RobotKind::Arm(_)) => unreachable!(),
    };
    // The point that this program drives to its goals becomes the base.
    let free = |model: &Model, name: &str| {
        let mut name = name.to_owned();
        while model.links.iter().any(|l| l.name == name) {
            name.push('_');
        }
        name
    };
    let root = model.root().context("the model has no root")?.to_owned();
    let has_mesh = skin.model.is_some();
    let base = free(&model, base);
    let place = if has_mesh { *origin } else { [0.0; 3] };
    model.joints.insert(
        0,
        fixed(&format!("{base}_joint"), &base, &root, at(place, 0.0)),
    );
    model.links.insert(
        0,
        Link {
            name: base.clone(),
            ..Default::default()
        },
    );
    let mut home = pose.clone();
    let carried = match cfg.carried_arm() {
        Some(arm) => {
            let carried = carry(&mut model, &base, arm, load(&arm.urdf)?)?;
            let joints = carried.joints.iter().cloned();
            home.extend(joints.zip(arm.home.iter().copied()));
            Some(carried)
        }
        None => None,
    };
    let mut laser_link = None;
    if let Some(lidar) = cfg.lidar() {
        let laser = free(&model, "laser");
        let joint = format!("{laser}_joint");
        let mut link = Link {
            name: laser.clone(),
            ..Default::default()
        };
        if !has_mesh && matches!(cfg.kind, RobotKind::Mobile(_)) {
            let shape = Geometry::Cylinder {
                radius: 0.05,
                length: 0.06,
            };
            paint(&mut link, Pose::identity(), shape, DARK, false);
        }
        let (parent, place) = match (&lidar.on, &carried) {
            (Some(on), Some(arm)) => arm.place(on, lidar.position)?,
            _ => (base.clone(), at(lidar.position, 0.0)),
        };
        model.joints.push(fixed(&joint, &parent, &laser, place));
        model.links.push(link);
        laser_link = Some(laser);
    }
    Ok(Built {
        model,
        home,
        laser: laser_link,
        carried,
    })
}

fn solid(name: &str, mass: f64, size: [f64; 3]) -> Link {
    Link {
        name: name.into(),
        inertial: Some(Inertial {
            pose: Pose::identity(),
            mass,
            inertia: Matrix3::from_diagonal(&Vector3::from(box_inertia(mass, size))),
        }),
        ..Default::default()
    }
}

fn paint(link: &mut Link, pose: Pose, geometry: Geometry, color: [f64; 4], solid: bool) {
    let shape = Shape {
        pose,
        geometry,
        color: Some(color),
    };
    if solid {
        link.collisions.push(shape.clone());
    }
    link.visuals.push(shape);
}

/// The same body as in this program's own physics.
fn wheels(m: &Mobile) -> Model {
    let [l, w, h] = m.size;
    let r = m.wheel_radius;
    let height = 0.4 * r + h / 2.0;
    let mut body = solid("base_link", 0.8 * m.mass, m.size);
    paint(
        &mut body,
        Pose::identity(),
        Geometry::Box(m.size),
        BODY,
        true,
    );
    let nose = Geometry::Box([0.02, 0.7 * w, 0.24 * h]);
    paint(
        &mut body,
        at([l / 2.0, 0.0, 0.1 * h], 0.0),
        nose,
        LIGHT,
        false,
    );
    let driven = m.drive == Drive::Differential;
    let feet: &[[f64; 2]] = if driven {
        &[[0.42, 0.0], [-0.42, 0.0]]
    } else {
        &[[0.38, 0.4], [0.38, -0.4], [-0.38, 0.4], [-0.38, -0.4]]
    };
    let mut castors = solid("castors", 0.1 * m.mass, m.size);
    for [x, y] in feet {
        let place = at([x * l, y * w, r / 2.0 - height], 0.0);
        paint(&mut castors, place, Geometry::Sphere(r / 2.0), DARK, true);
    }
    // `base_link` is above the base, so the joint of the base lifts it.
    let mut links = vec![
        Link {
            name: "chassis".into(),
            ..Default::default()
        },
        body,
        castors,
    ];
    let mut joints = vec![
        fixed(
            "base_link_joint",
            "chassis",
            "base_link",
            at([0.0, 0.0, height], 0.0),
        ),
        fixed("castors_joint", "base_link", "castors", Pose::identity()),
    ];
    for (side, y) in [("left", m.track / 2.0), ("right", -m.track / 2.0)] {
        if !driven {
            break;
        }
        let name = format!("{side}_wheel");
        let mut wheel = solid(&name, 0.05 * m.mass, [1.73 * r, 0.02, 1.73 * r]);
        let upright = Pose::rotation(Vector3::x() * FRAC_PI_2);
        let tyre = Geometry::Cylinder {
            radius: r,
            length: 0.02,
        };
        paint(&mut wheel, upright, tyre, DARK, true);
        links.push(wheel);
        joints.push(Joint {
            kind: JointKind::Continuous,
            axis: Vector3::y(),
            min: -1.0,
            max: 1.0,
            speed: Some((m.max_speed + m.max_turn * m.track / 2.0) / r),
            effort: Some(m.mass * 2.0 * r),
            ..fixed(
                &format!("{name}_joint"),
                "base_link",
                &name,
                at([0.0, y, r - height], 0.0),
            )
        });
    }
    Model {
        name: "robot".into(),
        links,
        joints,
    }
}

fn rotors(arm: f64) -> [[f64; 2]; 4] {
    let d = arm * FRAC_1_SQRT_2;
    [[d, d], [-d, d], [-d, -d], [d, -d]]
}

fn quadcopter(d: &Drone) -> Model {
    let (arm, r) = (d.arm_length, d.rotor_radius);
    let s = 0.35 * arm;
    let wide = 2.0 * (arm * FRAC_1_SQRT_2 + r);
    let mut body = solid("body", d.mass, [0.7 * wide, 0.7 * wide, 0.07]);
    let hull = Geometry::Box([2.6 * s, 2.0 * s, 0.07]);
    paint(&mut body, Pose::identity(), hull, BODY, true);
    let nose = Geometry::Box([0.02, 1.4 * s, 0.03]);
    paint(&mut body, at([1.3 * s, 0.0, 0.0], 0.0), nose, LIGHT, false);
    for [x, y] in rotors(arm) {
        let disc = Geometry::Cylinder {
            radius: r,
            length: 0.015,
        };
        paint(&mut body, at([x, y, 0.04], 0.0), disc, DARK, true);
        let beam = at([x / 2.0, y / 2.0, 0.01], y.atan2(x));
        paint(
            &mut body,
            beam,
            Geometry::Box([arm, 0.024, 0.02]),
            LIGHT,
            false,
        );
    }
    Model {
        name: "robot".into(),
        links: vec![body],
        joints: Vec::new(),
    }
}
