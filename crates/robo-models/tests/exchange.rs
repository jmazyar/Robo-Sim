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
