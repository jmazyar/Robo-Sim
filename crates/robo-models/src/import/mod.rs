//! Reads the formats of other programs.

mod mjcf;
mod sdf;
mod urdf;
pub mod world;

use crate::{Model, Warnings};
use anyhow::{Context, bail};
use std::path::Path;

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
        "sdf" | "world" => sdf::read(file, &mut warnings),
        other => bail!("'{other}' files are not supported. Use URDF, xacro, SDF or MJCF."),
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
