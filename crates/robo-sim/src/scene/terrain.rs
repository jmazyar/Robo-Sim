//! Uneven ground, `[terrain]` in a scene file: a grid of heights over the
//! floor, such as hills and slopes, given as numbers or as a picture. Robots
//! drive and walk on it; parts too steep for them are kept out of.

use anyhow::{Context, ensure};
use rapier3d::prelude::*;
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// Ground steeper than this, in degrees, is kept out of, unless a robot's
/// file gives its own `max_slope`: robots that drive or walk do not go up or
/// down it.
pub const STEEP: f64 = robo_msgs::DEFAULT_MAX_SLOPE;

/// The most heights along each side.
const MOST_HEIGHTS: usize = 1000;

/// The highest ground above the floor, in metres.
pub const HIGHEST: f32 = 25.0;

/// The most heights along each side that a picture gives without `cells`:
/// a larger picture is made smaller, to keep the ground light.
const MOST_FROM_PICTURE: usize = 256;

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
/// or with the heights from a greyscale picture, black low and white high:
///
/// ```toml
/// [terrain]
/// size = [40.0, 40.0]
/// image = "hills.png"
/// height = 3.0
/// ```
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Terrain {
    /// How far it reaches along x and along y, in metres, around the middle
    /// of the floor.
    pub size: [f32; 2],
    /// How many heights there are along x and along y: 2 or more each. With
    /// a picture, it is made this size; 0 for as many as it has pixels, up
    /// to 256 along each side.
    #[serde(default)]
    pub cells: [usize; 2],
    /// The heights, in metres above the floor, row by row: the first row
    /// at the lowest y, each row from the lowest x. Read from `image` when
    /// it gives one.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub heights: Vec<f32>,
    /// A greyscale PNG picture of the heights, 8 or 16 bits, relative to the
    /// scene file: seen from above, with its top at the highest y. Black is
    /// 0 and white `height`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub image: Option<PathBuf>,
    /// How high white is in `image`, in metres.
    #[serde(default = "super::one", skip_serializing_if = "super::is_one")]
    pub height: f32,
    pub color: Option<[f32; 3]>,
}

impl Terrain {
    /// Whether its sizes and heights make sense. Heights that a picture
    /// gives are read with the scene file: see `read_picture`.
    pub fn check(&self) -> anyhow::Result<()> {
        let [sx, sy] = self.size;
        ensure!(
            sx.is_finite() && sy.is_finite() && sx > 0.0 && sy > 0.0,
            "terrain: size must be more than 0"
        );
        ensure!(
            self.height.is_finite() && (0.0..=HIGHEST).contains(&self.height),
            "terrain: height must be from 0 to {HIGHEST} m, not {}",
            self.height
        );
        if self.image.is_some() && self.heights.is_empty() {
            return match self.cells {
                [0, 0] => Ok(()),
                _ => self.check_cells(),
            };
        }
        self.check_cells()?;
        let [nx, ny] = self.cells;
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
        ensure!(
            self.heights.iter().all(|h| (0.0..=HIGHEST).contains(h)),
            "terrain: each height must be from 0 to {HIGHEST} m above the floor"
        );
        Ok(())
    }

    /// Whether there are 2 to `MOST_HEIGHTS` heights along each side.
    fn check_cells(&self) -> anyhow::Result<()> {
        let [nx, ny] = self.cells;
        ensure!(
            (2..=MOST_HEIGHTS).contains(&nx) && (2..=MOST_HEIGHTS).contains(&ny),
            "terrain: cells must be from 2 to {MOST_HEIGHTS} along each side, not [{nx}, {ny}]"
        );
        Ok(())
    }

    /// Whether it has all its heights: not before a picture is read.
    fn ready(&self) -> bool {
        let [nx, ny] = self.cells;
        nx >= 2 && ny >= 2 && self.heights.len() == nx * ny
    }

    /// Reads `image`, if it names a picture, into `heights`, and makes
    /// `image` the picture's path from here. `folder`: the scene file's,
    /// which `image` is relative to.
    pub fn read_picture(&mut self, folder: &Path) -> anyhow::Result<()> {
        let Some(file) = &self.image else {
            return Ok(());
        };
        let file = folder.join(file);
        let picture = image::open(&file)
            .with_context(|| format!("terrain: cannot read the picture {}", file.display()))?
            .into_luma16();
        let (w, h) = (picture.width() as usize, picture.height() as usize);
        ensure!(
            w >= 2 && h >= 2,
            "terrain: the picture {} must be at least 2 by 2 pixels",
            file.display()
        );
        if self.cells == [0, 0] {
            self.cells = [w.min(MOST_FROM_PICTURE), h.min(MOST_FROM_PICTURE)];
        }
        self.check_cells()?;
        let [nx, ny] = self.cells;
        let grey = |x: usize, y: usize| {
            f32::from(picture.get_pixel(x as u32, y as u32).0[0]) / f32::from(u16::MAX)
        };
        // Between the four pixels around u, v, counted in pixels.
        let between = |u: f32, v: f32| {
            let (x, y) = ((u as usize).min(w - 2), (v as usize).min(h - 2));
            let (fu, fv) = (u - x as f32, v - y as f32);
            let top = grey(x, y) + fu * (grey(x + 1, y) - grey(x, y));
            let bottom = grey(x, y + 1) + fu * (grey(x + 1, y + 1) - grey(x, y + 1));
            top + fv * (bottom - top)
        };
        let mut heights = Vec::with_capacity(nx * ny);
        for j in 0..ny {
            // The picture's top row is at the highest y.
            let v = (ny - 1 - j) as f32 * (h - 1) as f32 / (ny - 1) as f32;
            for i in 0..nx {
                let u = i as f32 * (w - 1) as f32 / (nx - 1) as f32;
                heights.push(self.height * between(u, v));
            }
        }
        self.heights = heights;
        self.image = Some(file);
        self.check()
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

    /// The cell that x, y is in, and how far along it, from 0 to 1, along x
    /// and along y. None outside the grid.
    fn cell_at(&self, [x, y]: [f32; 2]) -> Option<(usize, usize, f32, f32)> {
        if !self.ready() {
            return None;
        }
        let [dx, dy] = self.step();
        let u = (x + self.size[0] / 2.0) / dx;
        let v = (y + self.size[1] / 2.0) / dy;
        let [nx, ny] = self.cells;
        let (last_u, last_v) = ((nx - 1) as f32, (ny - 1) as f32);
        if !(0.0..=last_u).contains(&u) || !(0.0..=last_v).contains(&v) {
            return None;
        }
        let (i, j) = ((u as usize).min(nx - 2), (v as usize).min(ny - 2));
        Some((i, j, u - i as f32, v - j as f32))
    }

    /// The height of the `i`th point of the `j`th row.
    fn at(&self, i: usize, j: usize) -> f32 {
        self.heights[j * self.cells[0] + i]
    }

    /// How high the ground is at x, y, in metres: between the heights around
    /// it. None outside the grid.
    pub fn height_at(&self, p: [f32; 2]) -> Option<f32> {
        let (i, j, fu, fv) = self.cell_at(p)?;
        let low = self.at(i, j) + fu * (self.at(i + 1, j) - self.at(i, j));
        let high = self.at(i, j + 1) + fu * (self.at(i + 1, j + 1) - self.at(i, j + 1));
        Some(low + fv * (high - low))
    }

    /// How fast the ground rises at x, y along x and along y, in metres per
    /// metre. None outside the grid.
    pub fn slope_at(&self, p: [f32; 2]) -> Option<[f32; 2]> {
        let (i, j, fu, fv) = self.cell_at(p)?;
        let [dx, dy] = self.step();
        let low = self.at(i + 1, j) - self.at(i, j);
        let high = self.at(i + 1, j + 1) - self.at(i, j + 1);
        let left = self.at(i, j + 1) - self.at(i, j);
        let right = self.at(i + 1, j + 1) - self.at(i + 1, j);
        Some([
            (low + fv * (high - low)) / dx,
            (left + fu * (right - left)) / dy,
        ])
    }

    /// Makes it `cells` heights along x and along y, each between the
    /// heights around it now, as the scene editor does.
    pub fn resize(&mut self, cells: [usize; 2]) {
        let [nx, ny] = cells.map(|n| n.clamp(2, MOST_HEIGHTS));
        if !self.ready() {
            self.cells = [nx, ny];
            return;
        }
        let [last_u, last_v] = self.cells.map(|n| (n - 1) as f32);
        let mut heights = Vec::with_capacity(nx * ny);
        for j in 0..ny {
            let v = j as f32 * last_v / (ny - 1) as f32;
            for i in 0..nx {
                let u = i as f32 * last_u / (nx - 1) as f32;
                heights.push(self.between(u, v));
            }
        }
        self.cells = [nx, ny];
        self.heights = heights;
    }

    /// The height at u, v, counted in heights along x and along y from the
    /// first: between the four around it.
    fn between(&self, u: f32, v: f32) -> f32 {
        let [nx, ny] = self.cells;
        let (i, j) = ((u as usize).min(nx - 2), (v as usize).min(ny - 2));
        let (fu, fv) = (u - i as f32, v - j as f32);
        let low = self.at(i, j) + fu * (self.at(i + 1, j) - self.at(i, j));
        let high = self.at(i, j + 1) + fu * (self.at(i + 1, j + 1) - self.at(i, j + 1));
        low + fv * (high - low)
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

    /// The fixed ground in the physics, with its colour. Its collider is
    /// marked `GROUND`. None while its heights are not read.
    pub(super) fn build(&self, world: &mut PhysicsWorld) -> Option<(ColliderHandle, [f32; 3])> {
        if !self.ready() {
            return None;
        }
        let (vertices, triangles) = self.mesh();
        let shape = SharedShape::trimesh(vertices, triangles).ok()?;
        let ground = ColliderBuilder::new(shape)
            .friction(super::FLOOR_GRIP)
            .user_data(crate::robots::GROUND);
        let (_, collider) = world.insert(RigidBodyBuilder::fixed(), ground);
        Some((collider, self.color.unwrap_or(GRASS)))
    }

    /// The parts too steep to go on, more than `limit` degrees, as
    /// `Brain::set_keep_out` takes areas.
    pub fn steep_areas(&self, limit: f64) -> Vec<[f64; 4]> {
        if !self.ready() {
            return Vec::new();
        }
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
            image: None,
            height: 1.0,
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
        assert_eq!(hill.slope_at([-1.0, 0.5]), Some([0.5, 0.0]));
        let (vertices, triangles) = hill.mesh();
        assert_eq!((vertices.len(), triangles.len()), (6, 4));
        // 1 m up over 2 m is about 27°: too steep.
        assert_eq!(hill.steep_areas(STEEP).len(), 1);
        assert!(hill.steep_areas(30.0).is_empty());
        let mut finer = hill.clone();
        finer.resize([5, 3]);
        finer.check().unwrap();
        assert_eq!(finer.height_at([0.0, 0.0]), Some(1.0));
        assert_eq!(finer.height_at([-1.0, -1.0]), Some(0.5));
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

    #[test]
    fn heights_stay_between_the_floor_and_25_m() {
        let sunk = Terrain {
            heights: vec![0.0, -1.0, 0.0, 0.0, 1.0, 0.0],
            ..hill()
        };
        let why = sunk.check().unwrap_err().to_string();
        assert!(why.contains("from 0 to 25"), "{why}");
        let towering = Terrain {
            heights: vec![0.0, 30.0, 0.0, 0.0, 1.0, 0.0],
            ..hill()
        };
        assert!(towering.check().is_err());
        let white = Terrain {
            height: 100.0,
            ..hill()
        };
        assert!(white.check().is_err());
    }

    /// A folder of its own for a test's files, empty.
    fn folder(test: &str) -> PathBuf {
        let name = format!("robo-sim-{test}-{}", std::process::id());
        let dir = std::env::temp_dir().join(name);
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn heights_come_from_a_picture() {
        let dir = folder("terrain-picture");
        // 3 by 2 pixels: black, grey and white along the top row, which is
        // at the highest y; black along the bottom row.
        let grey = vec![0, 128, 255, 0, 0, 0];
        let picture = image::GrayImage::from_raw(3, 2, grey).unwrap();
        picture.save(dir.join("hills.png")).unwrap();
        let text = "size = [4.0, 2.0]\nimage = \"hills.png\"\nheight = 2.0\n";
        let mut ground: Terrain = toml::from_str(text).unwrap();
        ground.check().unwrap();
        assert!(ground.height_at([0.0, 0.0]).is_none(), "not read yet");
        ground.read_picture(&dir).unwrap();
        assert_eq!(ground.cells, [3, 2]);
        assert_eq!(ground.heights[..3], [0.0; 3]);
        assert_eq!(ground.heights[3], 0.0);
        assert!((ground.heights[4] - 2.0 * 128.0 / 255.0).abs() < 1e-4);
        assert_eq!(ground.heights[5], 2.0);
        assert_eq!(ground.image, Some(dir.join("hills.png")));

        // 16 bits, made to 5 by 3 heights.
        type Deep = image::ImageBuffer<image::Luma<u16>, Vec<u16>>;
        let deep: Vec<u16> = vec![0, u16::MAX, 0, u16::MAX];
        let picture = Deep::from_raw(2, 2, deep).unwrap();
        picture.save(dir.join("ramp.png")).unwrap();
        let text = "size = [4.0, 2.0]\ncells = [5, 3]\nimage = \"ramp.png\"\n";
        let mut ramp: Terrain = toml::from_str(text).unwrap();
        ramp.read_picture(&dir).unwrap();
        assert_eq!(ramp.heights.len(), 15);
        // From 0 at the lowest x to 1 m, white, at the highest.
        assert_eq!(ramp.height_at([-2.0, 0.0]), Some(0.0));
        assert_eq!(ramp.height_at([2.0, 0.0]), Some(1.0));
        assert!((ramp.height_at([0.0, 1.0]).unwrap() - 0.5).abs() < 1e-5);

        let mut missing = Terrain {
            image: Some("none.png".into()),
            heights: Vec::new(),
            ..hill()
        };
        let why = missing.read_picture(&dir).unwrap_err();
        assert!(format!("{why:#}").contains("none.png"), "{why:#}");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
