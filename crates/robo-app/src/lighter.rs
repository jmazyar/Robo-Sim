//! Fewer triangles for detailed meshes, so that slow computers can draw them.
//! Robots from their makers often come with meshes of a million triangles.

use bevy::math::Vec3;
use std::collections::{HashMap, HashSet};

/// The corners of a mesh, and its triangles as indexes into them.
pub type Parts = (Vec<[f32; 3]>, Vec<[u32; 3]>);

/// Joins the corners that lie in the same cell of a grid over the mesh, and
/// drops the triangles that collapse, until at most `most` are left. Smaller
/// meshes are kept as they are.
pub fn simplify(vertices: Vec<[f32; 3]>, triangles: Vec<[u32; 3]>, most: usize) -> Parts {
    if triangles.len() <= most || vertices.is_empty() {
        return (vertices, triangles);
    }
    let (mut low, mut high) = (Vec3::MAX, Vec3::MIN);
    for &v in &vertices {
        low = low.min(v.into());
        high = high.max(v.into());
    }
    let size = (high - low).max(Vec3::splat(1e-6));
    // A surface cut by a grid has about as many triangles as cells it
    // touches, which grow with the square of the cells along a side.
    let mut side = ((most as f32).sqrt() as u32).max(2);
    loop {
        let grid = Grid { low, size, side };
        let (fewer, kept) = grid.join(&vertices, &triangles);
        if kept.len() <= most || side <= 2 {
            return (fewer, kept);
        }
        side = (side * 3 / 4).max(2);
    }
}

struct Grid {
    low: Vec3,
    size: Vec3,
    /// Cells along each side.
    side: u32,
}

impl Grid {
    fn cell(&self, v: [f32; 3]) -> [u32; 3] {
        let share = (Vec3::from(v) - self.low) / self.size;
        let cells = share * self.side as f32;
        let last = self.side - 1;
        cells.to_array().map(|c| (c as u32).min(last))
    }

    /// Each cell's corners become one, in their middle.
    fn join(&self, vertices: &[[f32; 3]], triangles: &[[u32; 3]]) -> Parts {
        let mut cells = HashMap::new();
        let mut sums: Vec<(Vec3, f32)> = Vec::new();
        let mut moved = Vec::with_capacity(vertices.len());
        for &v in vertices {
            let next = sums.len() as u32;
            let index = *cells.entry(self.cell(v)).or_insert(next);
            if index == next {
                sums.push((Vec3::ZERO, 0.0));
            }
            let (sum, count) = &mut sums[index as usize];
            *sum += Vec3::from(v);
            *count += 1.0;
            moved.push(index);
        }
        let middle = |(sum, count): (Vec3, f32)| (sum / count).to_array();
        let fewer = sums.into_iter().map(middle).collect();
        let mut seen = HashSet::new();
        let mut kept = Vec::new();
        for &t in triangles {
            let [Some(a), Some(b), Some(c)] = t.map(|i| moved.get(i as usize).copied()) else {
                continue;
            };
            if a == b || b == c || a == c {
                continue;
            }
            // The same triangle, whichever corner comes first.
            let turns = [[a, b, c], [b, c, a], [c, a, b]];
            if seen.insert(turns.into_iter().min()) {
                kept.push([a, b, c]);
            }
        }
        (fewer, kept)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A ball of `rings` × `rings` × 2 triangles.
    fn ball(rings: u32) -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
        let mut vertices = Vec::new();
        for i in 0..=rings {
            let up = std::f32::consts::PI * i as f32 / rings as f32;
            for j in 0..=rings {
                let around = std::f32::consts::TAU * j as f32 / rings as f32;
                let (s, c) = (up.sin(), up.cos());
                vertices.push([s * around.cos(), s * around.sin(), c]);
            }
        }
        let mut triangles = Vec::new();
        let row = rings + 1;
        for i in 0..rings {
            for j in 0..rings {
                let a = i * row + j;
                triangles.push([a, a + row, a + 1]);
                triangles.push([a + 1, a + row, a + row + 1]);
            }
        }
        (vertices, triangles)
    }

    #[test]
    fn small_meshes_are_kept() {
        let (vertices, triangles) = ball(10);
        let (v, t) = simplify(vertices.clone(), triangles.clone(), 1_000);
        assert_eq!((v, t), (vertices, triangles));
    }

    #[test]
    fn large_meshes_get_few_triangles_and_keep_their_shape() {
        let (vertices, triangles) = ball(300);
        let (v, t) = simplify(vertices, triangles, 4_000);
        assert!(t.len() <= 4_000, "{} triangles", t.len());
        assert!(t.len() > 400, "only {} triangles", t.len());
        assert!(t.iter().flatten().all(|&i| (i as usize) < v.len()));
        // The corners still lie near the ball's surface.
        for p in &v {
            let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
            assert!((0.8..=1.01).contains(&r), "radius {r}");
        }
    }
}
