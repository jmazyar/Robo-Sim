//! A scene in USD for NVIDIA Isaac Sim, and what its script needs to drive the robot.

use super::{Export, FLOOR, Object};
use crate::mesh::{self, Triangle};
use crate::model::{GREY, Geometry, MeshWriter, Pose};
use anyhow::{Context, bail};
use robo_msgs::{Drive, RobotKind};
use serde_json::{Value, json};
use std::collections::HashMap;
use std::fs;
use std::path::Path;

/// Runs inside Isaac Sim: loads the files below and connects them to ROS 2.
const SCRIPT: &str = include_str!("isaac_sim.py");

const RUN: &str = "Open it in NVIDIA Isaac Sim 5.0 or newer.\n\
                   Isaac Sim needs a computer with an NVIDIA RTX graphics card.\n\n\
                   From this folder, run:\n  \
                   <Isaac Sim folder>/python.sh isaac_sim.py     (Linux)\n  \
                   <Isaac Sim folder>\\python.bat isaac_sim.py    (Windows)\n\n\
                   Add --headless to run it without a window. The script loads the robot\n\
                   (robot.urdf) and the scene (scene.usda), and starts ROS 2. setup.json\n\
                   tells it where the robot starts, its topics and its speed limits.\n\n";

const CONNECT: &str = "To control it from Robo-Sim like a real robot, start the Zenoh bridge\n\
                       (zenoh-bridge-ros2dds) and connect in the app under Real robot, as for\n\
                       Gazebo.\n\n";

impl Export<'_> {
    /// Writes everything but the README into `to`.
    pub fn isaac(&self, to: &Path, meshes: &mut MeshWriter) -> anyhow::Result<()> {
        fs::write(to.join("robot.urdf"), self.robot.urdf(meshes)?)?;
        for o in &self.others {
            let file = to.join(format!("{}.urdf", o.name));
            fs::write(file, o.robot.urdf(meshes)?)?;
        }
        fs::write(to.join("scene.usda"), self.usd()?)?;
        let mut setup = self.setup();
        if !self.others.is_empty() {
            let others: Vec<Value> = self.others.iter().map(Self::setup).collect();
            setup["others"] = Value::Array(others);
        }
        let setup = serde_json::to_string_pretty(&setup)?;
        fs::write(to.join("setup.json"), setup + "\n")?;
        fs::write(to.join("isaac_sim.py"), SCRIPT)?;
        Ok(())
    }

    /// The scene without the robot, which the script adds from robot.urdf.
    fn usd(&self) -> anyhow::Result<String> {
        let [fx, fy] = self.floor;
        let mut u = Usd {
            text: format!(
                "#usda 1.0\n(\n    defaultPrim = \"World\"\n    doc = \"{} in {}, from Robo-Sim\"\n    metersPerUnit = 1\n    upAxis = \"Z\"\n)\n",
                text(&self.cfg.name),
                text(&self.scene)
            ),
            depth: 0,
        };
        u.open("Xform", "World", &[]);
        u.open("PhysicsScene", "PhysicsScene", &[]);
        u.line("vector3f physics:gravityDirection = (0, 0, -1)");
        u.line("float physics:gravityMagnitude = 9.81");
        u.close();
        u.open("DistantLight", "sun", &[]);
        u.line("float inputs:angle = 1");
        u.line("float inputs:intensity = 3000");
        u.line("float3 xformOp:rotateXYZ = (20, 0, 30)");
        u.line("uniform token[] xformOpOrder = [\"xformOp:rotateXYZ\"]");
        u.close();
        // A box below the floor, as in the URDF of the scene.
        u.open("Cube", "floor", &[COLLISION]);
        u.line("double size = 1");
        u.line("float3[] extent = [(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)]");
        u.paint(FLOOR);
        let under = Pose::translation(0.0, 0.0, -0.05);
        u.place(&under, Some([fx, fy, 0.1]));
        u.close();
        for t in &self.things {
            u.object(t)?;
        }
        u.close();
        Ok(u.text)
    }

    /// What the script needs to know, as described in its own file.
    fn setup(&self) -> Value {
        let cfg = self.cfg;
        let base = self.robot.root().unwrap_or_default();
        let lidar = cfg.lidar().map(|l| {
            // The link that `robot` adds for it.
            let link = self.laser.as_deref().unwrap_or(base);
            json!({
                "link": link,
                "xyz": l.position.map(round),
                "range_min": l.min_range,
                "range_max": l.range,
                "samples": l.rays,
                "fov": round(l.fov.to_radians()),
                "rate": 10.0,
            })
        });
        // As the drive pad of the app has them.
        let (kind, drive, [forward, sideways, turn, up]) = match &cfg.kind {
            RobotKind::Mobile(m) => {
                let (drive, aside) = match m.drive {
                    Drive::Differential => ("differential", 0.0),
                    Drive::Omni => ("omni", m.max_speed),
                };
                let limits = [m.max_speed, aside, m.max_turn, 0.0];
                ("mobile", Some(drive), limits)
            }
            RobotKind::Legged(l) => {
                let limits = [l.max_speed, l.max_sideways, l.max_turn, 0.0];
                ("legged", None, limits)
            }
            RobotKind::Drone(d) => {
                let limits = [d.max_speed, d.max_speed, 1.0, d.max_climb];
                ("drone", None, limits)
            }
            RobotKind::Arm(_) => ("arm", None, [0.0; 4]),
        };
        let carried = self.carried.as_ref();
        let (arm_joints, gripper_joints): (Vec<&str>, Vec<&str>) = match (&cfg.kind, carried) {
            (RobotKind::Arm(a), _) => (
                (self.robot.chain(&a.tool_link).into_iter())
                    .map(|j| j.name.as_str())
                    .collect(),
                (a.gripper.iter())
                    .flat_map(|g| g.joints.iter().map(String::as_str))
                    .collect(),
            ),
            // As they are named in robot.urdf.
            (_, Some(arm)) => (
                arm.joints.iter().map(String::as_str).collect(),
                arm.gripper.iter().map(String::as_str).collect(),
            ),
            _ => (Vec::new(), Vec::new()),
        };
        let t = &cfg.topics;
        let topic = |name: &str| self.topic(name.trim_start_matches('/'));
        let p = self.start.translation;
        let yaw = self.start.rotation.euler_angles().2;
        let start = [p.x, p.y, p.z, yaw].map(round);
        let mut setup = json!({
            "name": cfg.name,
            "robot": "robot.urdf",
            "scene": "scene.usda",
            "kind": kind,
            "drive": drive,
            "start": start,
            "fixed_base": self.is_arm(),
            "base_link": base,
            "home": self.home,
            "topics": {
                "cmd_vel": topic(&t.cmd_vel),
                "cmd_vel_stamped": t.cmd_vel_stamped,
                "odom": topic(&t.odom),
                "scan": topic(&t.scan),
                "joint_states": topic(&t.joint_states),
                "joint_trajectory": topic(&t.joint_trajectory),
                "gripper": topic(&t.gripper),
            },
            "lidar": lidar,
            "limits": {"forward": forward, "sideways": sideways, "turn": turn, "up": up},
            "arm_joints": arm_joints,
            "gripper_joints": gripper_joints,
        });
        // Another robot: its own file, prim, and frames.
        if !self.prefix.is_empty() {
            setup["robot"] = json!(format!("{}.urdf", self.name));
            setup["prim"] = json!(self.name);
            setup["frame_prefix"] = json!(self.prefix);
        }
        setup
    }

    pub fn about_isaac(&self) -> String {
        let t = &self.cfg.topics;
        let topic = |name: &str| format!("/{}", name.trim_start_matches('/'));
        let mut s = RUN.to_owned();
        if let RobotKind::Arm(a) = &self.cfg.kind {
            s += &format!(
                "The arm stands fixed on the floor. It follows joint trajectories on\n{} and sends its joint positions on {}.",
                topic(&t.joint_trajectory),
                topic(&t.joint_states)
            );
            if a.gripper.is_some() {
                s += &format!(" Its gripper follows {}.", topic(&t.gripper));
            }
        } else {
            s += &format!(
                "The robot follows velocities on {} and sends where it is on {}",
                topic(&t.cmd_vel),
                topic(&t.odom)
            );
            if self.cfg.lidar().is_some() {
                s += &format!(",\nand its laser scans on {}", topic(&t.scan));
            }
            s += ".\nIt moves as one body with the velocity that it is given. Wheels and legs\n\
                  don't turn, as in Gazebo.";
            if self.carried.is_some() {
                s += &format!(
                    "\nIts arm follows joint trajectories on {} and sends its joint positions\n\
                     on {}.",
                    topic(&t.joint_trajectory),
                    topic(&t.joint_states)
                );
            }
        }
        s += "\n\n";
        s += CONNECT;
        let p = self.start.translation;
        // Degrees, as in the scene file; setup.json has the radians.
        let heading = self.start.rotation.euler_angles().2.to_degrees();
        s += &format!(
            "It starts at x {:.3}, y {:.3}, z {:.3} m, facing {heading:.1} degrees.\n",
            p.x, p.y, p.z
        );
        if !self.home.is_empty() {
            s += "Its joints start at:\n";
            for (name, q) in &self.home {
                s += &format!("  {name}: {q}\n");
            }
        }
        s
    }
}

const COLLISION: &str = "PhysicsCollisionAPI";

/// A USD file being written, and how deep it is in its prims.
struct Usd {
    text: String,
    depth: usize,
}

impl Usd {
    /// Starts `def kind "name"`, which `close` ends.
    fn open(&mut self, kind: &str, name: &str, schemas: &[&str]) {
        let pad = "    ".repeat(self.depth);
        if self.depth <= 1 {
            self.text.push('\n');
        }
        self.text += &format!("{pad}def {kind} \"{name}\"");
        if !schemas.is_empty() {
            self.text += &format!(
                " (\n{pad}    prepend apiSchemas = [{}]\n{pad})",
                quoted(schemas)
            );
        }
        self.text += &format!("\n{pad}{{\n");
        self.depth += 1;
    }

    fn line(&mut self, line: &str) {
        let pad = "    ".repeat(self.depth);
        self.text += &format!("{pad}{line}\n");
    }

    fn close(&mut self) {
        self.depth -= 1;
        let pad = "    ".repeat(self.depth);
        self.text += &format!("{pad}}}\n");
    }

    fn place(&mut self, pose: &Pose, scale: Option<[f64; 3]>) {
        let t = pose.translation;
        let at = tuple(&[t.x, t.y, t.z], 4);
        self.line(&format!("double3 xformOp:translate = {at}"));
        let q = pose.rotation.quaternion();
        let orient = tuple(&[q.w, q.i, q.j, q.k], 6);
        self.line(&format!("quatf xformOp:orient = {orient}"));
        let mut order = vec!["xformOp:translate", "xformOp:orient"];
        if let Some(scale) = scale {
            let scale = tuple(&scale, 4);
            self.line(&format!("float3 xformOp:scale = {scale}"));
            order.push("xformOp:scale");
        }
        self.line(&format!(
            "uniform token[] xformOpOrder = [{}]",
            quoted(&order)
        ));
    }

    fn paint(&mut self, [r, g, b, a]: [f64; 4]) {
        let color = tuple(&[r, g, b], 4);
        self.line(&format!("color3f[] primvars:displayColor = [{color}]"));
        if a < 1.0 {
            let a = num(a, 4);
            self.line(&format!("float[] primvars:displayOpacity = [{a}]"));
        }
    }

    /// Without a mass it stays where it is. 3D models are kept as their
    /// triangles, since Isaac Sim can't read their files.
    fn object(&mut self, t: &Object) -> anyhow::Result<()> {
        let name = identifier(&t.name);
        let body: &[&str] = match t.mass {
            Some(_) => &["PhysicsRigidBodyAPI", "PhysicsMassAPI"],
            None => &[],
        };
        let solid = [&[COLLISION][..], body].concat();
        let color = t.color.unwrap_or(GREY);
        match &t.geometry {
            Geometry::Box(size) => {
                self.open("Cube", &name, &solid);
                self.line("double size = 1");
                self.line("float3[] extent = [(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)]");
                self.mass(t.mass);
                self.paint(color);
                self.place(&t.pose, Some(*size));
            }
            Geometry::Cylinder { radius, length } => {
                self.open("Cylinder", &name, &solid);
                self.line(&format!("double radius = {}", num(*radius, 4)));
                self.line(&format!("double height = {}", num(*length, 4)));
                self.line("uniform token axis = \"Z\"");
                let [r, h] = [*radius, length / 2.0];
                self.extent([-r, -r, -h], [r, r, h]);
                self.mass(t.mass);
                self.paint(color);
                self.place(&t.pose, None);
            }
            Geometry::Sphere(radius) => {
                self.open("Sphere", &name, &solid);
                self.line(&format!("double radius = {}", num(*radius, 4)));
                let r = *radius;
                self.extent([-r; 3], [r; 3]);
                self.mass(t.mass);
                self.paint(color);
                self.place(&t.pose, None);
            }
            Geometry::Mesh { file, scale, pose } => {
                let parts = mesh::load(file, *scale, pose)
                    .with_context(|| format!("cannot read the mesh {}", file.display()))?;
                if parts.is_empty() {
                    bail!("the mesh {} is empty", file.display());
                }
                self.open("Xform", &name, body);
                self.mass(t.mass);
                self.place(&t.pose, None);
                // Moving bodies need a convex shape in PhysX.
                let shape = match t.mass {
                    Some(_) => "convexHull",
                    None => "none",
                };
                for (i, part) in parts.iter().enumerate() {
                    let schemas = [COLLISION, "PhysicsMeshCollisionAPI"];
                    self.open("Mesh", &format!("part_{}", i + 1), &schemas);
                    self.line(&format!(
                        "uniform token physics:approximation = \"{shape}\""
                    ));
                    self.triangles(&part.triangles);
                    self.paint(t.color.or(part.color).unwrap_or(GREY));
                    self.close();
                }
            }
        }
        self.close();
        Ok(())
    }

    fn mass(&mut self, mass: Option<f64>) {
        if let Some(m) = mass {
            self.line(&format!("float physics:mass = {}", num(m, 4)));
        }
    }

    fn extent(&mut self, low: [f64; 3], high: [f64; 3]) {
        let [low, high] = [tuple(&low, 4), tuple(&high, 4)];
        self.line(&format!("float3[] extent = [{low}, {high}]"));
    }

    /// A mesh whose triangles share their corners.
    fn triangles(&mut self, triangles: &[Triangle]) {
        let mut index = HashMap::new();
        let mut points: Vec<[f64; 3]> = Vec::new();
        let mut faces = Vec::with_capacity(3 * triangles.len());
        for p in triangles.iter().flatten() {
            let i = *index.entry(p.map(f32::to_bits)).or_insert_with(|| {
                points.push(p.map(f64::from));
                points.len() - 1
            });
            faces.push(i.to_string());
        }
        let mut low = [f64::INFINITY; 3];
        let mut high = [f64::NEG_INFINITY; 3];
        for p in &points {
            for ((low, high), v) in low.iter_mut().zip(&mut high).zip(p) {
                *low = low.min(*v);
                *high = high.max(*v);
            }
        }
        let points: Vec<String> = points.iter().map(|p| tuple(p, 4)).collect();
        let counts = vec!["3"; triangles.len()];
        self.line("uniform token subdivisionScheme = \"none\"");
        self.extent(low, high);
        self.line(&format!("point3f[] points = [{}]", points.join(", ")));
        self.line(&format!("int[] faceVertexCounts = [{}]", counts.join(", ")));
        self.line(&format!("int[] faceVertexIndices = [{}]", faces.join(", ")));
    }
}

/// A name that USD accepts.
fn identifier(name: &str) -> String {
    let mut out: String = (name.chars())
        .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
        .collect();
    if !out.starts_with(|c: char| c.is_ascii_alphabetic() || c == '_') {
        out.insert(0, '_');
    }
    out
}

/// Inside the quotes of a USD string.
fn text(s: &str) -> String {
    s.replace('\\', "\\\\")
        .replace('"', "\\\"")
        .replace('\n', " ")
}

fn quoted(names: &[&str]) -> String {
    let names: Vec<String> = names.iter().map(|n| format!("\"{n}\"")).collect();
    names.join(", ")
}

fn round(v: f64) -> f64 {
    (v * 1e4).round() / 1e4 + 0.0
}

fn num(v: f64, digits: i32) -> String {
    let f = 10f64.powi(digits);
    ((v * f).round() / f + 0.0).to_string()
}

fn tuple(v: &[f64], digits: i32) -> String {
    let v: Vec<String> = v.iter().map(|v| num(*v, digits)).collect();
    format!("({})", v.join(", "))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn a_3d_model_is_written_as_its_triangles() {
        let dir = std::env::temp_dir().join("robo-isaac-mesh");
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let file: PathBuf = dir.join("corner.stl");
        let o = [0.0; 3];
        let [x, y, z] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let triangles = [[o, y, x], [o, x, z], [o, z, y], [x, y, z]];
        mesh::write_stl(&file, &triangles).unwrap();
        let mut u = Usd {
            text: String::new(),
            depth: 1,
        };
        for mass in [None, Some(2.0)] {
            let t = Object {
                name: "model 1".into(),
                pose: Pose::translation(1.0, 2.0, 0.0),
                geometry: Geometry::Mesh {
                    file: file.clone(),
                    scale: [2.0; 3],
                    pose: Pose::identity(),
                },
                color: None,
                mass,
            };
            u.object(&t).unwrap();
        }
        let s = u.text;
        assert_eq!(s.matches("def Xform \"model_1\"").count(), 2, "{s}");
        assert!(s.contains("physics:approximation = \"none\""), "{s}");
        assert!(s.contains("physics:approximation = \"convexHull\""), "{s}");
        assert!(s.contains("\"PhysicsRigidBodyAPI\", \"PhysicsMassAPI\""));
        assert!(s.contains("float physics:mass = 2"), "{s}");
        // Four corners, shared by the four triangles.
        assert!(s.contains("point3f[] points = [(0, 0, 0), (0, 2, 0), (2, 0, 0), (0, 0, 2)]"));
        assert!(s.contains("int[] faceVertexCounts = [3, 3, 3, 3]"), "{s}");
        assert_eq!(s.matches('{').count(), s.matches('}').count());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn names_are_usd_identifiers() {
        assert_eq!(identifier("box_1"), "box_1");
        assert_eq!(identifier("1 crate-a"), "_1_crate_a");
        assert_eq!(identifier(""), "_");
    }
}
