//! Imports small models of every format and compares where the tool ends up.

use nalgebra::{Isometry3, Vector3};
use robo_brain::kinematics::Chain;
use robo_models::library::{self, Kind};
use robo_msgs::{RobotConfig, RobotKind};
use std::f64::consts::FRAC_PI_2;
use std::fs;
use std::path::PathBuf;

/// An empty folder for one test.
fn folder(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("robo-models-{}-{name}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn tool(robot: &RobotConfig, q: &[f64]) -> [f64; 3] {
    let RobotKind::Arm(arm) = &robot.kind else {
        panic!("not an arm")
    };
    Chain::of(arm).unwrap().tool(q).translation.vector.into()
}

fn close(a: [f64; 3], b: [f64; 3]) {
    let off = a
        .iter()
        .zip(b)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
    assert!(off < 1e-6, "{a:?} is not {b:?}");
}

#[test]
fn mjcf_joints_away_from_the_bodys_origin() {
    let dir = folder("mjcf");
    fs::write(
        dir.join("two.xml"),
        r#"<mujoco model="two"><compiler angle="radian"/>
        <worldbody><body name="base"><geom type="box" size=".1 .1 .1"/>
          <body name="upper" pos="0 0 1">
            <joint name="a" axis="0 1 0" range="-2 2"/>
            <geom type="capsule" fromto="0 0 0 1 0 0" size=".05" mass="1"/>
            <body name="lower" pos="1 0 0">
              <joint name="b" pos="0.5 0 0" axis="0 0 1" range="-2 2"/>
              <geom type="sphere" size=".05" mass="1"/>
              <site name="tip" pos="1 0 0"/>
            </body></body></body></worldbody></mujoco>"#,
    )
    .unwrap();
    let (file, _) = library::import(&dir.join("two.xml"), Kind::Arm, &dir.join("robots")).unwrap();
    // The masses of the shapes count.
    let urdf = fs::read_to_string(file.with_file_name("model.urdf")).unwrap();
    assert_eq!(urdf.matches("<mass value=\"1\"").count(), 2, "{urdf}");
    let robot = RobotConfig::load(file).unwrap();
    close(tool(&robot, &[0.0, 0.0]), [2.0, 0.0, 1.0]);
    // The second joint turns around a point half a metre into its body.
    close(tool(&robot, &[0.0, FRAC_PI_2]), [1.5, 0.5, 1.0]);
    close(tool(&robot, &[FRAC_PI_2, 0.0]), [0.0, 0.0, -1.0]);
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn xacro_with_packages_and_meshes() {
    let dir = folder("xacro");
    let package = dir.join("my_arm");
    fs::create_dir_all(package.join("urdf")).unwrap();
    fs::create_dir_all(package.join("meshes")).unwrap();
    fs::write(
        package.join("package.xml"),
        "<package><name>my_arm</name></package>",
    )
    .unwrap();
    fs::write(
        package.join("meshes/part.obj"),
        "v 0 0 0\nv 100 0 0\nv 0 100 0\nv 0 0 100\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n",
    )
    .unwrap();
    fs::write(
        package.join("urdf/arm.xacro"),
        r#"<robot name="arm" xmlns:xacro="http://www.ros.org/wiki/xacro">
        <xacro:property name="length" value="0.4"/>
        <xacro:macro name="part" params="name"><link name="${name}"><visual><geometry>
          <mesh filename="package://my_arm/meshes/part.obj" scale="0.001 0.001 0.001"/>
        </geometry></visual></link></xacro:macro>
        <xacro:part name="base"/><xacro:part name="arm"/><link name="tool0"/>
        <joint name="j" type="revolute"><parent link="base"/><child link="arm"/>
          <axis xyz="0 0 1"/><limit lower="-3" upper="3" velocity="1" effort="10"/></joint>
        <joint name="t" type="fixed"><parent link="arm"/><child link="tool0"/>
          <origin xyz="${length} 0 0"/></joint></robot>"#,
    )
    .unwrap();
    let robots = dir.join("robots");
    let (file, warnings) =
        library::import(&package.join("urdf/arm.xacro"), Kind::Arm, &robots).unwrap();
    assert!(warnings.iter().any(|w| w.contains("mass")), "{warnings:?}");
    let robot = RobotConfig::load(&file).unwrap();
    close(tool(&robot, &[FRAC_PI_2]), [0.0, 0.4, 0.0]);
    // Both links share one mesh, which is now a plain STL file.
    let meshes: Vec<_> = fs::read_dir(robots.join("arm/meshes")).unwrap().collect();
    assert_eq!(meshes.len(), 1);
    // Nothing is overwritten.
    assert!(library::import(&package.join("urdf/arm.xacro"), Kind::Arm, &robots).is_err());
    fs::remove_dir_all(dir).unwrap();
}

/// Such as the description of a robot whose meshes stayed on it.
#[test]
fn missing_meshes_become_boxes() {
    let dir = folder("missing");
    let file = dir.join("far.urdf");
    fs::write(
        &file,
        "<robot name='far'><link name='a'><visual><geometry><mesh filename='package://far_away/meshes/a.stl'/></geometry></visual></link></robot>",
    )
    .unwrap();
    let robots = dir.join("robots");
    let (robot, warnings) = library::import(&file, Kind::Mobile, &robots).unwrap();
    assert!(warnings.iter().any(|w| w.contains("boxes")), "{warnings:?}");
    RobotConfig::load(&robot).unwrap();
    fs::remove_dir_all(dir).unwrap();
}

/// Two links, and a joint that hangs the first on itself: no tree.
const LOOP: &str = "<robot name='x'><link name='a'/><link name='b'/>\
                    <joint name='j' type='fixed'><parent link='a'/>\
                    <child link='a'/></joint></robot>";

#[test]
fn bad_files_leave_nothing_behind() {
    let dir = folder("bad");
    let robots = dir.join("robots");
    for (name, text) in [
        ("empty.urdf", "<robot name='x'></robot>"),
        ("broken.urdf", "<robot name='x'><link name="),
        ("picture.png", "not a robot"),
        ("loop.urdf", LOOP),
    ] {
        fs::write(dir.join(name), text).unwrap();
        assert!(
            library::import(&dir.join(name), Kind::Mobile, &robots).is_err(),
            "{name}"
        );
    }
    let left: Vec<_> = fs::read_dir(&robots).into_iter().flatten().collect();
    assert!(left.is_empty(), "{left:?}");
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn the_catalog_is_complete() {
    let catalog = library::catalog().unwrap();
    assert!(catalog.len() >= 34);
    for e in &catalog {
        assert!(!e.robot.maker.is_empty(), "{} has no maker", e.id);
        let Some(source) = &e.robot.source else {
            continue;
        };
        assert_eq!(
            source.commit.len(),
            40,
            "{}: use the full commit hash",
            e.id
        );
        assert!(
            source.files.contains(&source.file),
            "{}: run robo-check pin",
            e.id
        );
        let licensed = |f: &String| f.to_uppercase().contains("LICENSE");
        assert!(
            source.files.iter().any(licensed),
            "{} has no license file",
            e.id
        );
    }
}

/// A link with a small ball, so that it has a size and a mass.
fn ball(name: &str) -> String {
    format!(
        "<link name=\"{name}\"><inertial><mass value=\"1\"/>\
         <inertia ixx=\"0.01\" ixy=\"0\" ixz=\"0\" iyy=\"0.01\" iyz=\"0\" izz=\"0.01\"/></inertial>\
         <visual><geometry><sphere radius=\"0.02\"/></geometry></visual></link>"
    )
}

/// A joint of `kind` from `parent` to `child`, at `xyz` and turned `rpy`.
fn joint(kind: &str, [parent, child]: [&str; 2], xyz: &str, rpy: &str, axis: &str) -> String {
    format!(
        "<joint name=\"{child}_joint\" type=\"{kind}\"><parent link=\"{parent}\"/>\
         <child link=\"{child}\"/><origin xyz=\"{xyz}\" rpy=\"{rpy}\"/><axis xyz=\"{axis}\"/>\
         <limit lower=\"-2\" upper=\"2\" effort=\"10\" velocity=\"2\"/></joint>"
    )
}

/// A robot dog with an arm on its back, leaning a little, and a camera on
/// the arm's last link.
fn dog_with_arm() -> String {
    let mut urdf = "<robot name=\"dog\"><link name=\"trunk\"><visual><geometry>\
                    <box size=\"0.6 0.3 0.15\"/></geometry></visual></link>"
        .to_owned();
    for (leg, x, y) in [
        ("fl", 0.25, 0.1),
        ("fr", 0.25, -0.1),
        ("rl", -0.25, 0.1),
        ("rr", -0.25, -0.1),
    ] {
        let parts = ["hip", "thigh", "calf", "foot"];
        let [hip, thigh, calf, foot] = parts.map(|p| format!("{leg}_{p}"));
        for link in [&hip, &thigh, &calf, &foot] {
            urdf += &ball(link);
        }
        let at = format!("{x} {y} 0");
        urdf += &joint("revolute", ["trunk", &hip], &at, "0 0 0", "1 0 0");
        urdf += &joint("revolute", [&hip, &thigh], "0 0 0", "0 0 0", "0 1 0");
        urdf += &joint("revolute", [&thigh, &calf], "0 0 -0.15", "0 0 0", "0 1 0");
        urdf += &joint("fixed", [&calf, &foot], "0 0 -0.15", "0 0 0", "0 0 1");
    }
    let links = ["arm_base", "l1", "l2", "l3", "l4", "l5", "l6"];
    for link in links.iter().chain(&["wrist_camera", "tool0"]) {
        urdf += &ball(link);
    }
    // Turned left and leaning forward.
    let (mount, lean, up, still) = ("0.1 0 0.075", "0 0.1 0.5", "0 0 1", "0 0 0");
    urdf += &joint("fixed", ["trunk", "arm_base"], mount, lean, up);
    let steps = [
        ("0 0 0.05", "0 0 1"),
        ("0 0 0.05", "0 1 0"),
        ("0 0 0.2", "0 1 0"),
        ("0 0 0.2", "0 1 0"),
        ("0 0 0.05", "0 0 1"),
        ("0 0 0.05", "1 0 0"),
    ];
    for (pair, (xyz, axis)) in links.windows(2).zip(steps) {
        urdf += &joint("revolute", [pair[0], pair[1]], xyz, still, axis);
    }
    urdf += &joint("fixed", ["l6", "wrist_camera"], "0.03 0 0", still, up);
    urdf += &joint("fixed", ["l6", "tool0"], "0 0 0.03", still, up);
    urdf + "</robot>"
}

#[test]
fn an_arm_on_a_robot_dog_is_found() {
    let dir = folder("dog");
    let file = dir.join("dog.urdf");
    fs::write(&file, dog_with_arm()).unwrap();
    let robots = dir.join("robots");
    let (robot_file, warnings) = library::import(&file, Kind::Legged, &robots).unwrap();
    assert!(
        warnings.iter().any(|w| w.contains("arm.urdf")),
        "{warnings:?}"
    );
    let robot = RobotConfig::load(&robot_file).unwrap();
    let RobotKind::Legged(legged) = &robot.kind else {
        panic!("not legged")
    };
    let arm = robot.carried_arm().expect("no arm");
    assert_eq!(arm.tool_link, "tool0");
    assert_eq!(arm.home, vec![0.0; 6]);
    // The arm is in a file of its own, and the body keeps its legs.
    let body = fs::read_to_string(robot_file.with_file_name("model.urdf")).unwrap();
    assert!(!body.contains("\"l1\""), "{body}");
    assert!(body.contains("fl_calf"));
    let arm_urdf = fs::read_to_string(&arm.urdf).unwrap();
    assert_eq!(arm_urdf.matches("type=\"revolute\"").count(), 6);
    // The camera moves with the arm.
    let camera = &robot.cameras()[0];
    assert_eq!(camera.name, "wrist_camera");
    assert_eq!(camera.on.as_deref(), Some("wrist_camera"));
    // The tool is where it is in the file, for any joint angles.
    let q = [0.3, -0.4, 0.5, 0.2, -0.6, 0.7];
    let (model, _) = robo_models::read(&file, &dir, None).unwrap();
    let angles = (1..=6).map(|i| (format!("l{i}_joint"), q[i - 1])).collect();
    let want = model.poses(&angles).unwrap()["tool0"].translation.vector;
    let want = want + Vector3::from(legged.skin.origin);
    let mount = Vector3::from(arm.mount);
    let mount = Isometry3::new(mount, Vector3::z() * arm.mount_yaw.to_radians());
    let got = (mount * Chain::of(arm).unwrap().tool(&q))
        .translation
        .vector;
    assert!((got - want).norm() < 1e-3, "{got} is not {want}");
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn a_robot_dog_without_an_arm_keeps_its_legs() {
    let dir = folder("dog_alone");
    let text = dog_with_arm();
    // Without the arm: from its base on.
    let cut = text.find("<link name=\"arm_base\"").unwrap();
    let legs = text[..cut].to_owned() + "</robot>";
    let file = dir.join("dog.urdf");
    fs::write(&file, legs).unwrap();
    let (robot_file, _) = library::import(&file, Kind::Legged, &dir.join("robots")).unwrap();
    let robot = RobotConfig::load(&robot_file).unwrap();
    assert!(robot.carried_arm().is_none());
    assert!(!robot_file.with_file_name("arm.urdf").exists());
    fs::remove_dir_all(dir).unwrap();
}
