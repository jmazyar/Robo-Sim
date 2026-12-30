//! Uneven ground, `[terrain]` in a scene file: a grid of heights over the
//! floor, such as hills and slopes. Robots drive and walk on it; parts too
//! steep for them are kept out of.

use anyhow::ensure;
use rapier3d::prelude::*;
use serde::{Deserialize, Serialize};

/// Ground steeper than this, in degrees, is kept out of: robots that drive
/// or walk do not go up or down it.
pub const STEEP: f64 = 20.0;

/// The most heights along each side.
const MOST_HEIGHTS: usize = 1000;

/// How far the ground is above the floor where its height is 0, in metres,
/// so that the two are not drawn in the same place.
const LIFT: f32 = 0.002;

/// The colour of the ground, unless the scene gives one: grass.
const GRASS: [f32; 3] = [0.40, 0.52, 0.30];

/// A grid of heights over the middle of the floor, written
///
/// ```toml
/// [terrain]
/// size = [10.0, 8.0]
/// cells = [3, 2]
/// heights = [0.0, 0.5, 0.0,
///            0.0, 1.0, 0.2]
/// ```
///
/// Heights from pictures are not read yet: give them as numbers.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Terrain {
    /// How far it reaches along x and along y, in metres, around the middle
    /// of the floor.
    pub size: [f32; 2],
    /// How many heights there are along x and along y: 2 or more each.
    pub cells: [usize; 2],
    /// The heights, in metres above the floor, row by row: the first row
    /// at the lowest y, each row from the lowest x.
    pub heights: Vec<f32>,
    pub color: Option<[f32; 3]>,
}

impl Terrain {
    /// Whether its sizes and heights make sense.
    pub fn check(&self) -> anyhow::Result<()> {
        let [sx, sy] = self.size;
        ensure!(
            sx.is_finite() && sy.is_finite() && sx > 0.0 && sy > 0.0,
            "terrain: size must be more than 0"
        );
        let [nx, ny] = self.cells;
        ensure!(
            (2..=MOST_HEIGHTS).contains(&nx) && (2..=MOST_HEIGHTS).contains(&ny),
            "terrain: cells must be from 2 to {MOST_HEIGHTS} along each side, not [{nx}, {ny}]"
        );
        ensure!(
            self.heights.len() == nx * ny,
            "terrain: heights has {} values, but cells = [{nx}, {ny}] needs {}",
            self.heights.len(),
            nx * ny
        );
        ensure!(
            self.heights.iter().all(|h| h.is_finite()),
            "terrain: each height must be a plain number"
        );
        Ok(())
    }

    /// The distance between heights along x and along y, in metres.
    fn step(&self) -> [f32; 2] {
        let [nx, ny] = self.cells;
        [
            self.size[0] / (nx - 1) as f32,
            self.size[1] / (ny - 1) as f32,
        ]
    }

    /// Where the `i`th height along x of the `j`th row is: x, y and z.
    fn point(&self, i: usize, j: usize) -> Vector {
        let [dx, dy] = self.step();
        Vector::new(
            -self.size[0] / 2.0 + i as f32 * dx,
            -self.size[1] / 2.0 + j as f32 * dy,
            self.heights[j * self.cells[0] + i] + LIFT,
        )
    }

    /// How high the ground is at x, y, in metres: between the heights around
    /// it. None outside the grid.
    pub fn height_at(&self, [x, y]: [f32; 2]) -> Option<f32> {
        let [dx, dy] = self.step();
        let u = (x + self.size[0] / 2.0) / dx;
        let v = (y + self.size[1] / 2.0) / dy;
        let [nx, ny] = self.cells;
        let (last_u, last_v) = ((nx - 1) as f32, (ny - 1) as f32);
        if !(0.0..=last_u).contains(&u) || !(0.0..=last_v).contains(&v) {
            return None;
        }
        let (i, j) = ((u as usize).min(nx - 2), (v as usize).min(ny - 2));
        let (fu, fv) = (u - i as f32, v - j as f32);
        let h = |i: usize, j: usize| self.heights[j * nx + i];
        let low = h(i, j) + fu * (h(i + 1, j) - h(i, j));
        let high = h(i, j + 1) + fu * (h(i + 1, j + 1) - h(i, j + 1));
        Some(low + fv * (high - low))
    }

    /// Its surface as triangles, two per cell.
    fn mesh(&self) -> (Vec<Vector>, Vec<[u32; 3]>) {
        let [nx, ny] = self.cells;
        let mut vertices = Vec::with_capacity(nx * ny);
        for j in 0..ny {
            vertices.extend((0..nx).map(|i| self.point(i, j)));
        }
        let mut triangles = Vec::with_capacity(2 * (nx - 1) * (ny - 1));
        let at = |i: usize, j: usize| (j * nx + i) as u32;
        for j in 0..ny - 1 {
            for i in 0..nx - 1 {
                let [a, b, c, d] = [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)];
                // Counter-clockwise from above, so that they face up.
                triangles.push([a, b, c]);
                triangles.push([a, c, d]);
            }
        }
        (vertices, triangles)
    }

    /// The fixed ground in the physics, with its colour.
    pub(super) fn build(&self, world: &mut PhysicsWorld) -> Option<(ColliderHandle, [f32; 3])> {
        let (vertices, triangles) = self.mesh();
        let shape = SharedShape::trimesh(vertices, triangles).ok()?;
        let ground = ColliderBuilder::new(shape).friction(super::FLOOR_GRIP);
        let (_, collider) = world.insert(RigidBodyBuilder::fixed(), ground);
        Some((collider, self.color.unwrap_or(GRASS)))
    }

    /// The parts too steep to go on, more than `limit` degrees, as
    /// `Brain::set_keep_out` takes areas.
    pub fn steep_areas(&self, limit: f64) -> Vec<[f64; 4]> {
        let heights: Vec<f64> = self.heights.iter().map(|&h| h.into()).collect();
        robo_brain::GridMap::steep_areas(
            [0.0; 2],
            self.size.map(f64::from),
            self.cells,
            &heights,
            limit,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hill() -> Terrain {
        Terrain {
            size: [4.0, 2.0],
            cells: [3, 2],
            heights: vec![0.0, 1.0, 0.0, 0.0, 1.0, 0.0],
            color: None,
        }
    }

    #[test]
    fn heights_between_the_grid_s_points_are_in_between() {
        let hill = hill();
        hill.check().unwrap();
        assert_eq!(hill.height_at([0.0, 0.0]), Some(1.0));
        assert_eq!(hill.height_at([-1.0, 0.5]), Some(0.5));
        assert_eq!(hill.height_at([3.0, 0.0]), None);
        let (vertices, triangles) = hill.mesh();
        assert_eq!((vertices.len(), triangles.len()), (6, 4));
        // 1 m up over 2 m is about 27°: too steep.
        assert_eq!(hill.steep_areas(STEEP).len(), 1);
        assert!(hill.steep_areas(30.0).is_empty());
    }

    #[test]
    fn a_wrong_number_of_heights_says_how_many_are_needed() {
        let wrong = Terrain {
            heights: vec![0.0; 5],
            ..hill()
        };
        let why = wrong.check().unwrap_err().to_string();
        assert!(why.contains("needs 6"), "{why}");
    }
}
