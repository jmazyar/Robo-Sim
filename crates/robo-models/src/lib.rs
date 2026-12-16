//! Turns the model files that robot makers publish into packages for this
//! program. A package is a folder with `robot.toml`, `model.urdf`, and its
//! meshes, all in one simple format:
//!
//! - plain URDF, without xacro and without `package://`
//! - meshes as binary STL in metres

pub mod library;
mod mesh;
mod mjcf;
mod model;
mod urdf;

pub use model::Model;

use anyhow::{Context, bail};
use std::path::Path;

/// What the importer had to assume. Shown to the user.
pub type Warnings = Vec<String>;

/// Reads a URDF, xacro or MJCF file. `root` is the folder that contains the
/// file and every package it refers to.
pub fn read(
    file: &Path,
    root: &Path,
    joint_speed: Option<f64>,
) -> anyhow::Result<(Model, Warnings)> {
    let mut warnings = Warnings::new();
    let mut model = match extension(file).as_str() {
        "xacro" => urdf::read_xacro(file, root, &mut warnings),
        // Some makers use xacro in files that they call URDF.
        "urdf" if std::fs::read_to_string(file)?.contains("<xacro:") => {
            urdf::read_xacro(file, root, &mut warnings)
        }
        "urdf" => urdf::read(file, root, &mut warnings),
        // Both formats are XML files; the first tag tells them apart.
        "xml" | "mjcf" => {
            if std::fs::read_to_string(file)?.contains("<mujoco") {
                mjcf::read(file, &mut warnings)
            } else {
                urdf::read(file, root, &mut warnings)
            }
        }
        other => bail!("'{other}' files are not supported. Use URDF, xacro or MJCF."),
    }
    .with_context(|| format!("in {}", file.display()))?;
    model.complete(joint_speed, &mut warnings)?;
    Ok((model, warnings))
}

fn extension(path: &Path) -> String {
    path.extension()
        .unwrap_or_default()
        .to_string_lossy()
        .to_lowercase()
}
