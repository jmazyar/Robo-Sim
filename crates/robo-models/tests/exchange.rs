//! Writes a robot and a scene for other simulators, and reads them back.

use robo_brain::kinematics::Chain;
use robo_models::export::{Format, export};
use robo_models::import::world;
use robo_models::library::{self, Kind};
use robo_msgs::{RobotConfig, RobotKind};
use robo_sim::Scene;
use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// An empty folder of its own for every test.
fn folder(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("robo-exchange-{name}"));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

#[test]
fn a_scene_survives_the_way_there_and_back() {
    let dir = folder("scene");
    let robot = RobotConfig::load(root().join("robots/amr.toml")).unwrap();
    let scene = Scene::load(root().join("scenes/warehouse.toml")).unwrap();
    for (format, file) in [(Format::Gazebo, "world.sdf"), (Format::Mujoco, "scene.xml")] {
        let to = dir.join(format.name().to_lowercase());
        export(&robot, &scene, format, &to).unwrap();
        let (file, _) = world::import(&to.join(file), &dir.join("scenes")).unwrap();
        let back = Scene::load(file).unwrap();
        assert_eq!(back.start, scene.start, "{format:?}");
        assert_eq!(back.boxes.len(), scene.boxes.len());
        assert_eq!(back.cylinders.len(), scene.cylinders.len());
        for (a, b) in back.boxes.iter().zip(&scene.boxes) {
            assert_eq!((a.pos, a.size, a.mass), (b.pos, b.size, b.mass));
        }
    }
}

/// 3D models come back already turned, with a yaw of 0, so only the start and
/// the boxes keep their angles.
#[test]
fn angles_survive_the_way_there_and_back() {
    let dir = folder("angles");
    let robot = RobotConfig::load(root().join("robots/amr.toml")).unwrap();
    let mut scene = Scene::load(root().join("scenes/warehouse.toml")).unwrap();
    scene.start[2] = 60.0;
    // A shelf, which stands on the floor.
    assert_eq!(scene.boxes[4].pitch, 0.0);
    scene.boxes[4].yaw = 30.0;
    let same = |a: f32, b: f32| ((a - b + 180.0).rem_euclid(360.0) - 180.0).abs() < 1e-3;
    for (format, file) in [(Format::Gazebo, "world.sdf"), (Format::Mujoco, "scene.xml")] {
        let to = dir.join(format.name().to_lowercase());
        export(&robot, &scene, format, &to).unwrap();
        let (file, _) = world::import(&to.join(file), &dir.join("scenes")).unwrap();
        let back = Scene::load(file).unwrap();
        let heading = back.start[2];
        assert!(same(heading, 60.0), "{format:?}: the start faces {heading}");
        assert_eq!(back.boxes.len(), scene.boxes.len(), "{format:?}");
        for (a, b) in back.boxes.iter().zip(&scene.boxes) {
            assert!(same(a.yaw, b.yaw), "{format:?}: yaw {} is {}", b.yaw, a.yaw);
        }
    }
}

#[test]
fn an_arm_survives_the_way_there_and_back() {
    let dir = folder("arm");
    let robot = RobotConfig::load(root().join("robots/arm6.toml")).unwrap();
    let scene = Scene::load(root().join("scenes/workcell.toml")).unwrap();
    // Without `tool_offset`, which is in the robot file, not in the model.
    let tool = |robot: &RobotConfig, q: &[f64]| {
        let RobotKind::Arm(arm) = &robot.kind else {
            panic!("not an arm")
        };
        // The gripper's fingers must not be taken for the tool.
        assert_eq!(arm.tool_link, "tool0");
        let chain = Chain::load(&arm.urdf, &arm.tool_link).unwrap();
        chain.tool(q).translation.vector
    };
    let q = [0.4, 0.3, 1.1, -0.5, 0.7, 0.2];
    for (format, file) in [(Format::Mujoco, "scene.xml"), (Format::Urdf, "robot.urdf")] {
        let to = dir.join(format.name().to_lowercase());
        export(&robot, &scene, format, &to).unwrap();
        let (file, _) = library::import(&to.join(file), Kind::Arm, &dir.join("robots")).unwrap();
        let back = RobotConfig::load(file).unwrap();
        let off = (tool(&back, &q) - tool(&robot, &q)).norm();
        assert!(off < 1e-6, "{format:?}: the tool is {off} m off");
    }
}

#[test]
fn reads_what_gazebo_accepts() {
    let dir = folder("sdf");
    // Places relative to each other, an undeclared prefix, and a strange comment.
    let sdf = r#"<?xml version="1.0"?>
<!-- -- made by hand -- -->
<sdf version="1.9"><world name="Hall">
  <frame name="corner"><pose>2 1 0 0 0 1.5707963267948966</pose></frame>
  <model name="crate"><static>true</static>
    <pose relative_to="corner">1 0 0.5 0 0 0</pose>
    <gz:note>x</gz:note>
    <link name="l"><pose>0 0 0.1 0 90 0</pose>
      <collision name="c"><geometry><box><size>1 2 3</size></box></geometry></collision></link>
  </model>
  <model name="ramp"><static>true</static><pose degrees="true">-3 0 0.5 0 20 0</pose>
    <link name="l"><collision name="c"><geometry><box><size>2 1 0.1</size></box></geometry></collision></link>
  </model>
  <include><uri>model://nowhere</uri></include>
</world></sdf>"#;
    let sdf = sdf.replace(
        "<pose>0 0 0.1 0 90 0",
        "<pose degrees=\"true\">0 0 0.1 0 90 0",
    );
    let file = dir.join("hall.sdf");
    std::fs::write(&file, sdf).unwrap();
    let (scene, warnings) = world::import(&file, &dir.join("scenes")).unwrap();
    assert!(warnings.iter().any(|w| w.contains("model://nowhere")));
    let scene = Scene::load(scene).unwrap();
    let b = &scene.boxes[0];
    let near = |a: &[f32], b: &[f32]| a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-4);
    assert!(near(&b.pos, &[2.0, 2.0, 0.6]), "{:?}", b.pos);
    // Lying on its side: what was its length is now its height.
    assert_eq!(b.size[2], 1.0);
    assert_eq!(scene.meshes.len(), 1, "the ramp is a 3D model");
    assert!(scene.clearance([scene.start[0], scene.start[1]]) > 0.5);
}

#[test]
fn isaac_sim_gets_a_scene_and_what_its_script_needs() {
    let dir = folder("isaac");
    for (robot, scene, kind) in [("amr", "warehouse", "mobile"), ("arm6", "workcell", "arm")] {
        let cfg = RobotConfig::load(root().join(format!("robots/{robot}.toml"))).unwrap();
        let scene = Scene::load(root().join(format!("scenes/{scene}.toml"))).unwrap();
        let to = dir.join(robot);
        export(&cfg, &scene, Format::Isaac, &to).unwrap();
        for file in ["robot.urdf", "isaac_sim.py", "README.txt"] {
            assert!(to.join(file).is_file(), "{robot}: no {file}");
        }
        let setup = std::fs::read_to_string(to.join("setup.json")).unwrap();
        let setup: serde_json::Value = serde_json::from_str(&setup).unwrap();
        assert_eq!(setup["kind"], kind);
        assert_eq!(setup["fixed_base"], kind == "arm");
        assert_eq!(setup["robot"], "robot.urdf");
        assert_eq!(setup["scene"], "scene.usda");
        let t = &cfg.topics;
        for (key, name) in [
            ("cmd_vel", &t.cmd_vel),
            ("odom", &t.odom),
            ("scan", &t.scan),
            ("joint_states", &t.joint_states),
            ("joint_trajectory", &t.joint_trajectory),
            ("gripper", &t.gripper),
        ] {
            let name = name.trim_start_matches('/');
            assert_eq!(setup["topics"][key], name, "{key}");
        }
        assert_eq!(setup["start"].as_array().map(Vec::len), Some(4));
        let base = setup["base_link"].as_str().unwrap();
        let urdf = std::fs::read_to_string(to.join("robot.urdf")).unwrap();
        assert!(urdf.contains(&format!("<link name=\"{base}\">")), "{base}");
        if kind == "arm" {
            assert!(setup["lidar"].is_null());
            assert!(setup["drive"].is_null());
            let joints = setup["arm_joints"].as_array().unwrap();
            assert_eq!(joints.len(), 6);
            assert!(!setup["gripper_joints"].as_array().unwrap().is_empty());
        } else {
            assert_eq!(setup["drive"], "differential");
            assert_eq!(setup["lidar"]["link"], "laser");
            assert_eq!(setup["lidar"]["samples"], 360);
            assert!(setup["limits"]["forward"].as_f64().unwrap() > 0.0);
        }

        let usd = std::fs::read_to_string(to.join("scene.usda")).unwrap();
        assert!(usd.starts_with("#usda 1.0\n"));
        check_usd(&usd);
        assert!(usd.contains("def PhysicsScene \"PhysicsScene\""));
        // Both scenes have loose objects.
        assert!(usd.contains("\"PhysicsRigidBodyAPI\", \"PhysicsMassAPI\""));
    }
}

/// Brackets in pairs outside of strings, and no two prims at the same path.
fn check_usd(usd: &str) {
    let mut open = Vec::new();
    let mut quoted = false;
    let mut escaped = false;
    for c in usd.chars() {
        match c {
            _ if escaped => escaped = false,
            '\\' if quoted => escaped = true,
            '"' => quoted = !quoted,
            _ if quoted => {}
            '(' | '[' | '{' => open.push(c),
            ')' | ']' | '}' => {
                let pair = match c {
                    ')' => '(',
                    ']' => '[',
                    _ => '{',
                };
                assert_eq!(open.pop(), Some(pair), "a lone {c}");
            }
            _ => {}
        }
    }
    assert!(open.is_empty(), "not closed: {open:?}");
    assert!(!quoted);
    let mut paths = std::collections::HashSet::new();
    let mut path: Vec<&str> = Vec::new();
    let mut next = None;
    for line in usd.lines().map(str::trim) {
        if line.starts_with("def ") {
            let name = line.split('"').nth(1).unwrap();
            let full = format!("{}/{name}", path.join("/"));
            assert!(paths.insert(full.clone()), "{full} is there twice");
            next = Some(name);
        } else if line == "{" {
            path.push(next.take().expect("a prim's body"));
        } else if line == "}" {
            path.pop();
        }
    }
    assert!(path.is_empty());
}
