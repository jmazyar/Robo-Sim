//! MJCF files for MuJoCo.

use super::{Export, FLOOR, GRASS, color, list, rotors};
use crate::model::{GREY, Geometry, Joint, JointKind, MeshWriter, Pose, Shape, escape};
use robo_msgs::{Drive, RobotKind};
use std::collections::BTreeSet;
use std::fmt::Write as _;

/// Yaw torque per newton of thrust, in metres.
const ROTOR_DRAG: f64 = 0.016;

/// What the robot's bodies add to the rest of the file.
#[derive(Default)]
struct Parts {
    bodies: String,
    actuators: String,
    files: BTreeSet<String>,
    /// Start positions of all joints and targets of all actuators.
    positions: Vec<f64>,
    controls: Vec<f64>,
    /// What the robot's solid shapes collide with, beside their class: see
    /// `Export::contacts`.
    contact: String,
}

impl Export<'_> {
    pub fn mujoco(&self, meshes: &mut MeshWriter) -> anyhow::Result<String> {
        let mut p = Parts::default();
        let root = self.robot.root().unwrap_or_default().to_owned();
        self.body(&root, &self.start, 2, &mut p, meshes)?;
        for t in &self.things {
            let free = t.mass.is_some();
            writeln!(
                p.bodies,
                "    <body name=\"{}\" {}>{}",
                t.name,
                pose(&t.pose),
                if free { "<freejoint/>" } else { "" }
            )?;
            if free {
                p.positions.extend(free_joint(&t.pose));
            }
            let shape = Shape {
                pose: Pose::identity(),
                geometry: t.geometry.clone(),
                color: Some(t.color.unwrap_or(GREY)),
            };
            let mass = t.mass.map_or(String::new(), |m| format!(" mass=\"{m}\""));
            for g in geoms(&shape, meshes, &mut p.files)? {
                writeln!(p.bodies, "      <geom class=\"scene\" {g}{mass}/>")?;
            }
            p.bodies.push_str("    </body>\n");
        }
        self.motors(&mut p)?;
        // The other robots come after everything else, so that the first
        // robot's file stays as it was.
        for o in &self.others {
            p.contact = o.contacts(self.others.len());
            let root = o.robot.root().unwrap_or_default().to_owned();
            o.body(&root, &o.start, 2, &mut p, meshes)?;
            o.motors(&mut p)?;
        }
        let files: String = (p.files.iter())
            .map(|f| {
                let f = escape(f);
                // Flat parts have no volume, so count their surface.
                format!("    <mesh name=\"{f}\" file=\"{f}.stl\" inertia=\"shell\"/>\n")
            })
            .collect();
        let [fx, fy] = self.floor.map(|f| f / 2.0);
        let (field, ground) = self.heightfield();
        Ok(format!(
            r#"<mujoco model="{}">
  <compiler angle="radian" meshdir="meshes" autolimits="true" balanceinertia="true" boundmass="1e-6" boundinertia="1e-9"/>
  <option timestep="0.002" integrator="implicitfast"/>
  <statistic center="0 0 0.5" extent="{}"/>
  <visual><global offwidth="1280" offheight="720"/></visual>
  <default>
    <default class="visual"><geom group="2" contype="0" conaffinity="0" mass="0"/></default>
    <default class="collision"><geom group="3" contype="1" conaffinity="2" mass="0"/></default>
    <default class="castor"><geom group="3" contype="1" conaffinity="2" mass="0" condim="1" priority="1"/></default>
    <default class="scene"><geom contype="2" conaffinity="3"/></default>
  </default>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.4 0.5 0.6" rgb2="0 0 0" width="64" height="384"/>
{files}{field}  </asset>
  <worldbody>
    <light directional="true" pos="0 0 10" dir="-0.4 0.3 -0.9"/>
    <geom name="floor" class="scene" type="plane" size="{fx} {fy} 0.1" rgba="{}"/>
{ground}{}  </worldbody>
  <actuator>
{}  </actuator>
  <keyframe>
    <key name="home" qpos="{}" ctrl="{}"/>
  </keyframe>
</mujoco>
"#,
            self.name,
            fx.max(fy).max(1.0),
            list(&FLOOR),
            p.bodies,
            p.actuators,
            list(&p.positions),
            list(&p.controls),
        ))
    }

    /// The scene's uneven ground as a heightfield: its line among the assets
    /// and its line in the world, or nothing for none, or flat ground.
    fn heightfield(&self) -> (String, String) {
        let Some(t) = &self.ground else {
            return Default::default();
        };
        let low = t.heights.iter().copied().fold(f32::INFINITY, f32::min);
        let high = t.heights.iter().copied().fold(f32::NEG_INFINITY, f32::max);
        if high - low < 1e-4 {
            return Default::default();
        }
        // MuJoCo makes the heights go from 0 to 1, and then to the size's
        // third number. Its rows go from the lowest y, as the scene's do.
        let elevation: Vec<f64> = t.heights.iter().map(|h| f64::from(h - low)).collect();
        let [nx, ny] = t.cells;
        let [rx, ry] = t.size.map(|s| f64::from(s) / 2.0);
        let size = list(&[rx, ry, f64::from(high - low), 0.1]);
        let asset = format!(
            "    <hfield name=\"terrain\" nrow=\"{ny}\" ncol=\"{nx}\" size=\"{size}\" \
             elevation=\"{}\"/>\n",
            list(&elevation)
        );
        let rgba = list(&color(t.color.or(Some(GRASS))));
        let geom = format!(
            "    <geom name=\"terrain\" class=\"scene\" type=\"hfield\" hfield=\"terrain\" \
             pos=\"0 0 {low}\" rgba=\"{rgba}\"/>\n"
        );
        (asset, geom)
    }

    /// The `contype` and `conaffinity` of the solid shapes of another robot,
    /// of `others`: they collide with the scene, the first robot and the
    /// other robots, but not with themselves. Each robot after the first has
    /// a bit of its own.
    fn contacts(&self, others: usize) -> String {
        let bit = |i: usize| 1u32 << (i + 1);
        let all: u32 = (1..=others).map(bit).sum();
        let own = bit(self.number);
        format!(" contype=\"{own}\" conaffinity=\"{}\"", 3 | (all & !own))
    }

    /// The motors that are not at a joint: a drone's rotors, and what pushes
    /// a robot on omni wheels.
    fn motors(&self, p: &mut Parts) -> anyhow::Result<()> {
        let pre = escape(&self.prefix);
        if let RobotKind::Drone(d) = &self.cfg.kind {
            for (i, side) in [1.0, -1.0, 1.0, -1.0].iter().enumerate() {
                writeln!(
                    p.actuators,
                    "    <motor name=\"{pre}rotor_{}\" site=\"{pre}rotor_{}\" gear=\"0 0 1 0 0 {}\" ctrlrange=\"0 {}\"/>",
                    i + 1,
                    i + 1,
                    side * ROTOR_DRAG,
                    d.max_thrust / 4.0
                )?;
                p.controls.push(0.0);
            }
        }
        if let RobotKind::Mobile(m) = &self.cfg.kind
            && matches!(m.drive, Drive::Omni | Drive::Car | Drive::Boat)
        {
            // Its wheels are not simulated, so it is pushed.
            let force = m.mass * m.max_accel;
            for (name, gear, top) in [
                ("forward", "1 0 0 0 0 0", force),
                ("left", "0 1 0 0 0 0", force),
                ("turn", "0 0 0 0 0 1", force * m.radius()),
            ] {
                writeln!(
                    p.actuators,
                    "    <motor name=\"{pre}{name}\" site=\"{pre}base\" gear=\"{gear}\" ctrlrange=\"-{top} {top}\"/>"
                )?;
                p.controls.push(0.0);
            }
        }
        Ok(())
    }

    fn body(
        &self,
        name: &str,
        at: &Pose,
        depth: usize,
        p: &mut Parts,
        meshes: &mut MeshWriter,
    ) -> anyhow::Result<()> {
        let pad = "  ".repeat(depth);
        let Some(link) = self.robot.links.iter().find(|l| l.name == name) else {
            return Ok(());
        };
        let above = self.robot.joints.iter().find(|j| j.child == name);
        // Arms hold themselves up, as their controllers do.
        let calm = if self.in_arm(name) {
            " gravcomp=\"1\""
        } else {
            ""
        };
        // The other robots' names start with theirs.
        let pre = escape(&self.prefix);
        writeln!(
            p.bodies,
            "{pad}<body name=\"{pre}{}\" {}{calm}>",
            escape(name),
            pose(at)
        )?;
        match above {
            None if !self.is_arm() => {
                writeln!(p.bodies, "{pad}  <freejoint name=\"{pre}base_free\"/>")?;
                p.positions.extend(free_joint(at));
                writeln!(p.bodies, "{pad}  <site name=\"{pre}base\" group=\"4\"/>")?;
                if let RobotKind::Drone(d) = &self.cfg.kind {
                    for (i, [x, y]) in rotors(d.arm_length).iter().enumerate() {
                        writeln!(
                            p.bodies,
                            "{pad}  <site name=\"{pre}rotor_{}\" pos=\"{x} {y} 0\" size=\"0.01\" group=\"4\"/>",
                            i + 1
                        )?;
                    }
                }
            }
            Some(j) if j.kind != JointKind::Fixed => {
                self.joint(j, &pad, p)?;
            }
            _ => {}
        }
        if let Some(i) = &link.inertial {
            let (m, t) = (&i.inertia, i.pose.rotation.to_rotation_matrix());
            // The full matrix has to be in the directions of the body.
            let m = t.matrix() * m * t.matrix().transpose();
            let c = i.pose.translation;
            writeln!(
                p.bodies,
                "{pad}  <inertial pos=\"{}\" mass=\"{}\" fullinertia=\"{:e} {:e} {:e} {:e} {:e} {:e}\"/>",
                list(&[c.x, c.y, c.z]),
                i.mass,
                m[(0, 0)],
                m[(1, 1)],
                m[(2, 2)],
                m[(0, 1)],
                m[(0, 2)],
                m[(1, 2)]
            )?;
        }
        for v in &link.visuals {
            for g in geoms(v, meshes, &mut p.files)? {
                writeln!(p.bodies, "{pad}  <geom class=\"visual\" {g}/>")?;
            }
        }
        // Free wheels under a robot, which must not brake it.
        let lower = name.to_lowercase();
        let free = lower.contains("castor") || lower.contains("caster");
        let class = if free { "castor" } else { "collision" };
        for c in &link.collisions {
            for g in geoms(c, meshes, &mut p.files)? {
                let contact = &p.contact;
                writeln!(p.bodies, "{pad}  <geom class=\"{class}\"{contact} {g}/>")?;
            }
        }
        for j in self.robot.joints.iter().filter(|j| j.parent == name) {
            self.body(&j.child, &j.origin, depth + 1, p, meshes)?;
        }
        writeln!(p.bodies, "{pad}</body>")?;
        Ok(())
    }

    /// What a joint has to turn or push, in kg m² or kg.
    fn inertia_at(&self, joint: &Joint) -> anyhow::Result<f64> {
        let at = self.robot.poses(&self.home)?;
        let pivot = at[joint.child.as_str()];
        let axis = pivot.rotation * joint.axis;
        let (mut sum, mut open) = (0.005, vec![joint.child.as_str()]);
        while let Some(name) = open.pop() {
            let joints = self.robot.joints.iter().filter(|j| j.parent == name);
            open.extend(joints.map(|j| j.child.as_str()));
            let link = self.robot.links.iter().find(|l| l.name == name);
            let Some(i) = link.and_then(|l| l.inertial.as_ref()) else {
                continue;
            };
            if joint.kind == JointKind::Prismatic {
                sum += i.mass;
                continue;
            }
            let middle = (at[name] * i.pose).translation.vector;
            let away = (middle - pivot.translation.vector).cross(&axis);
            sum += i.mass * away.norm_squared() + i.inertia.trace() / 3.0;
        }
        Ok(sum)
    }

    fn joint(&self, j: &Joint, pad: &str, p: &mut Parts) -> anyhow::Result<()> {
        let name = escape(&format!("{}{}", self.prefix, j.name));
        let kind = match j.kind {
            JointKind::Prismatic => "slide",
            _ => "hinge",
        };
        let turns = j.kind == JointKind::Continuous;
        let range = if turns {
            String::new()
        } else {
            format!(" range=\"{} {}\"", j.min, j.max)
        };
        writeln!(
            p.bodies,
            "{pad}  <joint name=\"{name}\" type=\"{kind}\" axis=\"{}\"{range} armature=\"0.005\"/>",
            list(j.axis.as_slice())
        )?;
        let force = (j.effort.filter(|e| *e > 0.0))
            .map_or(String::new(), |e| format!(" forcerange=\"-{e} {e}\""));
        let arm = self.moves_arm(&j.name);
        let wheel = turns && !arm && matches!(self.cfg.kind, RobotKind::Mobile(_));
        let q = self.home.get(&j.name).copied().unwrap_or(0.0);
        // Not every model stands within its own limits at 0.
        let q = if turns { q } else { q.clamp(j.min, j.max) };
        p.positions.push(q);
        if wheel {
            writeln!(
                p.actuators,
                "    <velocity name=\"{name}\" joint=\"{name}\" kv=\"{}\"{force}/>",
                0.02 * self.robot.mass().max(0.1)
            )?;
            p.controls.push(0.0);
        } else {
            // Arms follow within about 0.1 s. Legs have to hold everything above.
            let kp = if arm {
                900.0 * self.inertia_at(j)?
            } else {
                5.0 * self.robot.mass().max(0.1)
            };
            writeln!(
                p.actuators,
                "    <position name=\"{name}\" joint=\"{name}\" kp=\"{kp}\" dampratio=\"1\"{force}/>"
            )?;
            p.controls.push(q);
        }
        Ok(())
    }
}

fn pose(p: &Pose) -> String {
    let t = p.translation;
    let q = p.rotation;
    format!(
        "pos=\"{}\" quat=\"{}\"",
        list(&[t.x, t.y, t.z]),
        list(&[q.w, q.i, q.j, q.k])
    )
}

fn free_joint(p: &Pose) -> [f64; 7] {
    let (t, q) = (p.translation, p.rotation);
    [t.x, t.y, t.z, q.w, q.i, q.j, q.k]
}

/// The attributes of every geom that a shape consists of.
fn geoms(
    s: &Shape,
    meshes: &mut MeshWriter,
    files: &mut BTreeSet<String>,
) -> anyhow::Result<Vec<String>> {
    let parts = match &s.geometry {
        Geometry::Box(size) => {
            let half = size.map(|v| v / 2.0);
            vec![(format!("type=\"box\" size=\"{}\"", list(&half)), None)]
        }
        Geometry::Cylinder { radius, length } => {
            let size = list(&[*radius, length / 2.0]);
            vec![(format!("type=\"cylinder\" size=\"{size}\""), None)]
        }
        Geometry::Sphere(r) => vec![(format!("type=\"sphere\" size=\"{r}\""), None)],
        Geometry::Mesh { file, scale, pose } => (meshes.files(file, *scale, pose)?.into_iter())
            .map(|(f, color)| {
                let tag = format!("type=\"mesh\" mesh=\"{}\"", escape(&f));
                files.insert(f);
                (tag, color)
            })
            .collect(),
    };
    let finish = |(shape, color): (String, Option<[f64; 4]>)| {
        let color = s.color.or(color).unwrap_or(GREY);
        format!("{shape} {} rgba=\"{}\"", pose(&s.pose), list(&color))
    };
    Ok(parts.into_iter().map(finish).collect())
}
