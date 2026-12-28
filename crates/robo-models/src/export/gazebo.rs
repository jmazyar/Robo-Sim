//! SDF worlds for Gazebo (gz-sim).

use super::{Export, FLOOR, box_inertia, list};
use crate::model::{GREY, Geometry, JointKind, MeshWriter, Model, Painted, Pose, escape};
use nalgebra::Matrix3;
use robo_msgs::RobotKind;
use std::collections::BTreeMap;
use std::fmt::Write as _;

/// The first robot's own shapes, which its laser scanner does not see. The
/// other robots' are the next bits.
const ROBOT: u32 = 2;

impl Export<'_> {
    pub fn gazebo(&self, meshes: &mut MeshWriter) -> anyhow::Result<String> {
        let [fx, fy] = self.floor;
        let mut s = format!(
            r#"<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{}">
    <physics name="default" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -0.9</direction>
    </light>
    <model name="floor">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>{fx} {fy}</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>{fx} {fy}</size></plane></geometry>{}</visual>
      </link>
    </model>
"#,
            escape(&self.scene),
            material(FLOOR)
        );
        for t in &self.things {
            writeln!(
                s,
                "    <model name=\"{}\">\n      <static>{}</static>\n      {}\n      <link name=\"link\">",
                t.name,
                t.mass.is_none(),
                pose(&t.pose)
            )?;
            if let Some(mass) = t.mass {
                let m = Matrix3::from_diagonal(&t.inertia(mass).into());
                s.push_str(&inertial(&Pose::identity(), mass, &m));
            }
            for (i, (geometry, _)) in shapes(&t.geometry, meshes)?.into_iter().enumerate() {
                writeln!(
                    s,
                    "        <collision name=\"collision_{i}\"><geometry>{geometry}</geometry></collision>\n        \
                     <visual name=\"visual_{i}\"><geometry>{geometry}</geometry>{}</visual>",
                    t.color.map_or(String::new(), material)
                )?;
            }
            s.push_str("      </link>\n    </model>\n");
        }
        for robot in std::iter::once(self).chain(&self.others) {
            if robot.is_arm() {
                robot.arm(&mut s, meshes)?;
            } else {
                robot.mover(&mut s, meshes)?;
            }
        }
        s.push_str("  </world>\n</sdf>\n");
        Ok(s)
    }

    /// Robots that move as a whole follow velocities, as in this program.
    fn mover(&self, s: &mut String, meshes: &mut MeshWriter) -> anyhow::Result<()> {
        let (size, up, mass) = match &self.cfg.kind {
            RobotKind::Mobile(m) => {
                let top = 0.4 * m.wheel_radius + m.size[2];
                ([m.size[0], m.size[1], top], top / 2.0, m.mass)
            }
            RobotKind::Legged(l) => (l.size, l.size[2] / 2.0, l.mass),
            RobotKind::Drone(d) => {
                let wide = 2.0 * d.radius();
                ([wide, wide, 0.1], 0.0, d.mass)
            }
            RobotKind::Arm(_) => unreachable!(),
        };
        let flies = matches!(self.cfg.kind, RobotKind::Drone(_));
        writeln!(
            s,
            "    <model name=\"{}\">\n      {}\n      <link name=\"base\">\n        <gravity>{}</gravity>",
            self.name,
            pose(&self.start),
            !flies
        )?;
        let middle = Pose::translation(0.0, 0.0, up);
        let m = Matrix3::from_diagonal(&box_inertia(mass, size).into());
        s.push_str(&inertial(&middle, mass, &m));
        // Without friction, because the velocity comes from the plugin below.
        let hull = match flies {
            true => Geometry::Cylinder {
                radius: size[0] / 2.0,
                length: size[2],
            },
            false => Geometry::Box(size),
        };
        for (geometry, _) in shapes(&hull, meshes)? {
            writeln!(
                s,
                "        <collision name=\"collision\">{}<geometry>{geometry}</geometry><surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>",
                pose(&middle)
            )?;
        }
        let at = self.robot.poses(&self.home)?;
        let mut n = 0;
        for l in &self.robot.links {
            for v in &l.visuals {
                let place = at[l.name.as_str()] * v.pose;
                for (geometry, color) in shapes(&v.geometry, meshes)? {
                    n += 1;
                    let color = v.color.or(color).unwrap_or(GREY);
                    let shown = visual(n, &place, &geometry, color, self.flag());
                    writeln!(s, "        {shown}")?;
                }
            }
        }
        let topics = &self.cfg.topics;
        if let Some(lidar) = self.cfg.lidar() {
            // On an arm, where it is at home.
            let place = (self.laser.as_ref())
                .and_then(|l| at.get(l.as_str()))
                .map_or(lidar.position, |p| p.translation.vector.into());
            writeln!(
                s,
                r#"        <sensor name="laser" type="gpu_lidar">
          <pose>{} 0 0 0</pose>
          <topic>{}</topic>
          <update_rate>10</update_rate>
          <lidar>
            <scan><horizontal><samples>{}</samples><resolution>1</resolution><min_angle>-3.14159265</min_angle><max_angle>{:.8}</max_angle></horizontal></scan>
            <range><min>{}</min><max>{}</max></range>
            <noise><type>gaussian</type><mean>0</mean><stddev>{}</stddev></noise>
            <visibility_mask>{}</visibility_mask>
          </lidar>
        </sensor>"#,
                list(&place),
                escape(&self.topic(&topics.scan)),
                lidar.rays,
                std::f64::consts::PI * (1.0 - 2.0 / lidar.rays as f64),
                lidar.min_range,
                lidar.range,
                lidar.noise,
                !self.flag()
            )?;
        }
        writeln!(
            s,
            r#"      </link>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
        <topic>{}</topic>
        <initial_linear>0 0 0</initial_linear>
      </plugin>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_topic>{}</odom_topic>
        <odom_frame>{}odom</odom_frame>
        <robot_base_frame>{}base</robot_base_frame>
        <odom_publish_frequency>50</odom_publish_frequency>
        <dimensions>{}</dimensions>
      </plugin>
    </model>"#,
            escape(&self.topic(&topics.cmd_vel)),
            escape(&self.topic(&topics.odom)),
            escape(&self.prefix),
            escape(&self.prefix),
            if flies { 3 } else { 2 }
        )?;
        Ok(())
    }

    /// Every joint of an arm follows a position.
    fn arm(&self, s: &mut String, meshes: &mut MeshWriter) -> anyhow::Result<()> {
        let robot = merged(&self.robot);
        // Links are placed as if all joints were at 0, and then move home.
        let at = robot.poses(&BTreeMap::new())?;
        writeln!(
            s,
            "    <model name=\"{}\">\n      {}",
            self.name,
            pose(&self.start)
        )?;
        for l in &robot.links {
            let name = escape(&l.name);
            writeln!(
                s,
                "      <link name=\"{name}\">\n        {}\n        <gravity>false</gravity>",
                pose(&at[l.name.as_str()])
            )?;
            match &l.inertial {
                Some(i) => s.push_str(&inertial(&i.pose, i.mass, &i.inertia)),
                None => {
                    let m = Matrix3::identity() * 0.001;
                    s.push_str(&inertial(&Pose::identity(), 0.1, &m));
                }
            }
            let mut n = 0;
            for v in &l.visuals {
                for (geometry, color) in shapes(&v.geometry, meshes)? {
                    n += 1;
                    let color = v.color.or(color).unwrap_or(GREY);
                    let shown = visual(n, &v.pose, &geometry, color, self.flag());
                    writeln!(s, "        {shown}")?;
                }
            }
            for c in &l.collisions {
                for (geometry, _) in shapes(&c.geometry, meshes)? {
                    n += 1;
                    writeln!(
                        s,
                        "        <collision name=\"collision_{n}\">{}<geometry>{geometry}</geometry></collision>",
                        pose(&c.pose)
                    )?;
                }
            }
            s.push_str("      </link>\n");
        }
        if let Some(root) = robot.root() {
            writeln!(
                s,
                "      <joint name=\"bolts\" type=\"fixed\"><parent>world</parent><child>{}</child></joint>",
                escape(root)
            )?;
        }
        for j in &robot.joints {
            let name = escape(&j.name);
            let (kind, limits) = match j.kind {
                JointKind::Prismatic => ("prismatic", true),
                JointKind::Continuous => ("revolute", false),
                _ => ("revolute", true),
            };
            let limits = if limits {
                format!("<lower>{}</lower><upper>{}</upper>", j.min, j.max)
            } else {
                String::new()
            };
            writeln!(
                s,
                r#"      <joint name="{name}" type="{kind}">
        <parent>{}</parent><child>{}</child>
        <axis><xyz>{}</xyz><limit>{limits}<effort>1e6</effort><velocity>{}</velocity></limit></axis>
      </joint>
      <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
        <joint_name>{name}</joint_name>
        <topic>{}{name}/position</topic>
        <use_velocity_commands>true</use_velocity_commands>
        <p_gain>5</p_gain>
        <cmd_max>{}</cmd_max><cmd_min>{}</cmd_min>
        <initial_position>{}</initial_position>
      </plugin>"#,
                escape(&j.parent),
                escape(&j.child),
                list(j.axis.as_slice()),
                j.speed.unwrap_or(1.0),
                escape(&self.prefix),
                j.speed.unwrap_or(1.0),
                -j.speed.unwrap_or(1.0),
                self.home.get(&j.name).copied().unwrap_or(0.0)
            )?;
        }
        writeln!(
            s,
            r#"      <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
        <topic>{}</topic>
      </plugin>
    </model>"#,
            escape(&self.topic(&self.cfg.topics.joint_states))
        )?;
        Ok(())
    }

    /// What its visuals are marked with, so that its own laser scanner does
    /// not see them, and the other robots' do.
    fn flag(&self) -> u32 {
        ROBOT << self.number
    }

    pub fn about_gazebo(&self) -> String {
        let t = &self.cfg.topics;
        let mut s =
            "Open it in Gazebo Harmonic or newer, from this folder:\n  gz sim -r world.sdf\n\n"
                .to_owned();
        if self.is_arm() {
            let joint = self
                .robot
                .joints
                .iter()
                .find(|j| j.kind != JointKind::Fixed);
            let name = joint.map_or("joint", |j| &j.name);
            s += &format!(
                "Move a joint (rad or m):\n  gz topic -t /{name}/position -m gz.msgs.Double -p 'data: 0.5'\n\n\
                 Joint positions come on the topic {}.\n",
                t.joint_states
            );
            return s;
        }
        s += &format!(
            "Drive the robot:\n  gz topic -t /{} -m gz.msgs.Twist -p 'linear: {{x: 0.5}}'\n\n\
             To use it with ROS 2, and to control it from Robo-Sim like a real robot,\n\
             run Gazebo's bridge:\n  ros2 run ros_gz_bridge parameter_bridge \\\n    \
             /{}@geometry_msgs/msg/Twist]gz.msgs.Twist \\\n    \
             /{}@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            t.cmd_vel, t.cmd_vel, t.odom
        );
        if self.cfg.lidar().is_some() {
            s += &format!(
                " \\\n    /{}@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                t.scan
            );
        }
        s + "\n\nIt moves with the velocity that it is given. Wheels and legs don't turn.\n"
    }
}

fn pose(p: &Pose) -> String {
    let (r, pitch, y) = p.rotation.euler_angles();
    let t = p.translation;
    format!("<pose>{}</pose>", list(&[t.x, t.y, t.z, r, pitch, y]))
}

fn material([r, g, b, a]: [f64; 4]) -> String {
    format!(
        "<material><ambient>{r} {g} {b} {a}</ambient><diffuse>{r} {g} {b} {a}</diffuse><specular>0.1 0.1 0.1 1</specular></material>"
    )
}

/// `flag`: the robot's, as `Export::flag` gives it.
fn visual(n: usize, at: &Pose, geometry: &str, color: [f64; 4], flag: u32) -> String {
    format!(
        "<visual name=\"visual_{n}\">{}<geometry>{geometry}</geometry>{}<visibility_flags>{flag}</visibility_flags></visual>",
        pose(at),
        material(color)
    )
}

fn inertial(at: &Pose, mass: f64, m: &Matrix3<f64>) -> String {
    format!(
        "        <inertial>{}<mass>{mass}</mass><inertia><ixx>{}</ixx><ixy>{}</ixy><ixz>{}</ixz><iyy>{}</iyy><iyz>{}</iyz><izz>{}</izz></inertia></inertial>\n",
        pose(at),
        m[(0, 0)],
        m[(0, 1)],
        m[(0, 2)],
        m[(1, 1)],
        m[(1, 2)],
        m[(2, 2)]
    )
}

fn shapes(g: &Geometry, meshes: &mut MeshWriter) -> anyhow::Result<Vec<Painted>> {
    let plain = match g {
        Geometry::Box(size) => format!("<box><size>{}</size></box>", list(size)),
        Geometry::Cylinder { radius, length } => {
            format!("<cylinder><radius>{radius}</radius><length>{length}</length></cylinder>")
        }
        Geometry::Sphere(r) => format!("<sphere><radius>{r}</radius></sphere>"),
        Geometry::Mesh { file, scale, pose } => {
            let files = meshes.files(file, *scale, pose)?.into_iter();
            let tag = |f: &str| format!("<mesh><uri>meshes/{}.stl</uri></mesh>", escape(f));
            return Ok(files.map(|(f, color)| (tag(&f), color)).collect());
        }
    };
    Ok(vec![(plain, None)])
}

/// Joins links without a joint between them. Physics engines that know every
/// link by its own position handle them badly.
fn merged(model: &Model) -> Model {
    let mut out = Model {
        name: model.name.clone(),
        links: Vec::new(),
        joints: model.joints.clone(),
    };
    let mut links: Vec<_> = (model.links.iter())
        .map(|l| crate::model::Link {
            name: l.name.clone(),
            inertial: l.inertial.clone(),
            visuals: l.visuals.clone(),
            collisions: l.collisions.clone(),
        })
        .collect();
    while let Some(i) = (out.joints.iter()).position(|j| j.kind == JointKind::Fixed) {
        let j = out.joints.remove(i);
        let Some(at) = links.iter().position(|l| l.name == j.child) else {
            continue;
        };
        let mut child = links.remove(at);
        for next in out.joints.iter_mut().filter(|n| n.parent == j.child) {
            next.parent = j.parent.clone();
            next.origin = j.origin * next.origin;
        }
        let Some(parent) = links.iter_mut().find(|l| l.name == j.parent) else {
            continue;
        };
        for s in child.visuals.iter_mut().chain(&mut child.collisions) {
            s.pose = j.origin * s.pose;
        }
        parent.visuals.append(&mut child.visuals);
        parent.collisions.append(&mut child.collisions);
        if let Some(mut i) = child.inertial {
            i.pose = j.origin * i.pose;
            parent.inertial = Some(match parent.inertial.take() {
                Some(p) => p.with(&i),
                None => i,
            });
        }
    }
    out.links = links;
    out
}
