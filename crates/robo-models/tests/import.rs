//! Imports small models of every format and compares where the tool ends up.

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
