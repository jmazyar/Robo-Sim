//! Mesh files: reads STL, OBJ and DAE, writes STL.

use crate::model::Pose;
use anyhow::ensure;
use nalgebra::Point3;
use std::io::Write;
use std::path::Path;

pub type Triangle = [[f32; 3]; 3];

pub struct Part {
    pub triangles: Vec<Triangle>,
    pub color: Option<[f64; 4]>,
}

/// Some Collada files keep their parts in a library of nodes, which the reader
/// would put in the wrong place and size.
pub fn is_nested(file: &Path) -> bool {
    file.extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("dae"))
        && std::fs::read(file).is_ok_and(|b| b.windows(14).any(|w| w == b"<instance_node"))
}

pub fn load(file: &Path, scale: [f64; 3], pose: &Pose) -> anyhow::Result<Vec<Part>> {
    ensure!(
        !is_nested(file),
        "this kind of Collada file is not supported"
    );
    let scene = mesh_loader::Loader::default().load(file)?;
    // A mirrored mesh would otherwise be inside out.
    let mirrored = scale.iter().product::<f64>() < 0.0;
    let mut parts: Vec<Part> = Vec::new();
    for (i, mesh) in scene.meshes.iter().enumerate() {
        let color = scene
            .materials
            .get(i)
            .and_then(|m| m.color.diffuse)
            .map(|c| c.map(f64::from));
        let place = |i: u32| -> anyhow::Result<[f32; 3]> {
            let v = mesh.vertices.get(i as usize).copied();
            let v = v.ok_or_else(|| anyhow::anyhow!("the mesh refers to a missing point"))?;
            let p = Point3::new(
                v[0] as f64 * scale[0],
                v[1] as f64 * scale[1],
                v[2] as f64 * scale[2],
            );
            let p = pose * p;
            ensure!(
                p.iter().all(|c| c.is_finite()),
                "the mesh contains invalid numbers"
            );
            Ok([p.x as f32, p.y as f32, p.z as f32])
        };
        let mut triangles = Vec::with_capacity(mesh.faces.len());
        for &[a, b, c] in &mesh.faces {
            let (b, c) = if mirrored { (c, b) } else { (b, c) };
            triangles.push([place(a)?, place(b)?, place(c)?]);
        }
        if triangles.is_empty() {
            continue;
        }
        match parts.iter_mut().find(|p| p.color == color) {
            Some(p) => p.triangles.append(&mut triangles),
            None => parts.push(Part { triangles, color }),
        }
    }
    Ok(parts)
}

pub fn write_stl(file: &Path, triangles: &[Triangle]) -> std::io::Result<()> {
    let mut out = Vec::with_capacity(84 + triangles.len() * 50);
    out.extend([0u8; 80]);
    out.extend((triangles.len() as u32).to_le_bytes());
    for [a, b, c] in triangles {
        let (u, v) = (sub(b, a), sub(c, a));
        let n = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        let len = n.iter().map(|x| x * x).sum::<f32>().sqrt().max(1e-20);
        for p in [&n.map(|x| x / len), a, b, c] {
            p.iter().for_each(|x| out.extend(x.to_le_bytes()));
        }
        out.extend([0, 0]);
    }
    std::fs::File::create(file)?.write_all(&out)
}

fn sub(a: &[f32; 3], b: &[f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
