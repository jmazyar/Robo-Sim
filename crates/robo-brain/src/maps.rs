//! Maps as files, in the format of ROS's map_server: a PGM image and a YAML
//! file. Maps that ROS tools such as slam_toolbox saved can be loaded too, and
//! so can a robot's own map as ROS sends it. Also finds where on a map the
//! robot stands.

use crate::grid::{CELL, Cell, GridMap, LIMIT, MARGIN, MOST_CELLS, OCCUPIED, WALL_HITS};
use crate::localize::align;
use anyhow::{Context, bail, ensure};
use nalgebra::{Isometry2, Vector2};
use robo_msgs::OccupancyGrid;
use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::path::Path;

/// Evidence of free space in a loaded map: certain, but not so certain that
/// anything new in it counts as something that moves.
const LOADED_FREE: i8 = -60;
/// In a ROS map message: from this on a cell is a wall, and up to `GRID_FREE`
/// it is free, as map_saver decides by default.
const GRID_OCCUPIED: i8 = 65;
const GRID_FREE: i8 = 25;

/// Where the robot stands on a map, as far as one scan tells.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Found {
    At(Isometry2<f64>),
    /// Several places fit, or none fits well.
    Unsure,
}

impl GridMap {
    /// Writes the YAML file `path` and an image beside it with the same name.
    pub fn save(&self, path: &Path) -> anyhow::Result<()> {
        let n = self.side;
        let known = |x: usize, y: usize| self.cells[y * n + x] != 0;
        let (mut x0, mut y0, mut x1, mut y1) = (n, n, 0, 0);
        for y in 0..n {
            for x in 0..n {
                if known(x, y) {
                    (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
                }
            }
        }
        ensure!(x0 <= x1, "the map is still empty");
        let (w, h) = (x1 - x0 + 1, y1 - y0 + 1);
        let mut image = format!("P5\n{w} {h}\n255\n").into_bytes();
        // The image's first row is the top of the map.
        for y in (y0..=y1).rev() {
            for x in x0..=x1 {
                let c = self.cells[y * n + x];
                image.push(match c {
                    _ if c >= OCCUPIED => 0,
                    _ if c < 0 => 254,
                    _ => 205,
                });
            }
        }
        let picture = path.with_extension("pgm");
        let name = picture
            .file_name()
            .context("the map needs a file name")?
            .to_string_lossy();
        let [ox, oy] = [
            self.origin[0] + x0 as f64 * CELL,
            self.origin[1] + y0 as f64 * CELL,
        ];
        let yaml = format!(
            "image: {name}\nmode: trinary\nresolution: {CELL}\norigin: [{ox:.3}, {oy:.3}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"
        );
        if let Some(folder) = path.parent() {
            std::fs::create_dir_all(folder)?;
        }
        std::fs::write(&picture, image)?;
        std::fs::write(path, yaml)?;
        Ok(())
    }

    /// Reads a map that `save` or a ROS tool wrote. `path` is the YAML file.
    pub fn load(path: &Path) -> anyhow::Result<Self> {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("cannot read map {}", path.display()))?;
        let mut image = None;
        let (mut resolution, mut origin) = (None, None);
        let (mut negate, mut occupied, mut free) = (false, 0.65, 0.196);
        for line in text.lines() {
            let line = line.split('#').next().unwrap_or_default();
            let Some((key, value)) = line.split_once(':') else {
                continue;
            };
            let value = value.trim().trim_matches(|c| c == '"' || c == '\'');
            let number = || value.parse::<f64>().ok();
            match key.trim() {
                "image" => image = Some(value.to_owned()),
                "resolution" => resolution = number(),
                "negate" => negate = value == "1" || value == "true",
                "occupied_thresh" => occupied = number().unwrap_or(occupied),
                "free_thresh" => free = number().unwrap_or(free),
                "origin" => {
                    let parts: Vec<f64> = (value.trim_matches(|c| c == '[' || c == ']'))
                        .split(',')
                        .filter_map(|v| v.trim().parse().ok())
                        .collect();
                    if parts.len() >= 2 {
                        origin = Some([parts[0], parts[1]]);
                    }
                }
                _ => {}
            }
        }
        let image = image.context("the map file names no image")?;
        let resolution = resolution
            .filter(|r| *r > 0.0)
            .context("the map file gives no resolution")?;
        let origin = origin.context("the map file gives no origin")?;
        let picture = path.parent().unwrap_or(Path::new(".")).join(&image);
        let bytes = std::fs::read(&picture)
            .with_context(|| format!("cannot read the map's image {}", picture.display()))?;
        let (w, h, pixels) = read_pgm(&bytes).with_context(|| {
            format!("{image}: only PGM images are supported, as ROS's map_saver writes them")
        })?;

        let place = Isometry2::translation(origin[0], origin[1]);
        Self::from_cells([w, h], resolution, place, |col, row| {
            // The image's first row is the top of the map.
            let v = f64::from(pixels[(h - 1 - row) * w + col]) / 255.0;
            let darkness = if negate { v } else { 1.0 - v };
            if darkness > occupied {
                Some(true)
            } else if darkness < free {
                Some(false)
            } else {
                None
            }
        })
    }

    /// A robot's own map, as ROS sends it. `place` moves it into the frame
    /// that the brain works in.
    pub fn from_grid(grid: &OccupancyGrid, place: Isometry2<f64>) -> anyhow::Result<Self> {
        let info = &grid.info;
        let (w, h) = (info.width as usize, info.height as usize);
        ensure!(
            info.resolution > 0.0 && w * h > 0 && grid.data.len() == w * h,
            "the robot's map is incomplete"
        );
        let [x, y, _] = info.origin.position;
        let corner = place * Isometry2::new(Vector2::new(x, y), info.origin.yaw());
        Self::from_cells(
            [w, h],
            f64::from(info.resolution),
            corner,
            |col, row| match grid.data[row * w + col] {
                v if v >= GRID_OCCUPIED => Some(true),
                v if (0..=GRID_FREE).contains(&v) => Some(false),
                _ => None,
            },
        )
    }

    /// A map that is known exactly, such as a simulated scene's: `size`
    /// cells of `resolution` metres, whose first cell has its corner at
    /// `corner`, x and y. `wall` tells for a column and a row whether the
    /// cell is a wall, free, or unknown (None).
    pub fn drawn(
        corner: [f64; 2],
        size: [usize; 2],
        resolution: f64,
        wall: impl Fn(usize, usize) -> Option<bool>,
    ) -> anyhow::Result<Self> {
        let place = Isometry2::translation(corner[0], corner[1]);
        Self::from_cells(size, resolution, place, wall)
    }

    /// A map from a grid of `size` cells of `resolution` metres. `corner` is
    /// where the corner of cell (0, 0) is, with x along the rows. `wall`
    /// tells for a column and a row, counted from that corner, whether the
    /// cell is a wall, free, or unknown (None). The map covers the grid,
    /// and at least 80 m x 80 m around its middle. Fails if walls or free
    /// space lie outside the most that maps cover: see `MOST_CELLS`.
    fn from_cells(
        [w, h]: [usize; 2],
        resolution: f64,
        corner: Isometry2<f64>,
        wall: impl Fn(usize, usize) -> Option<bool>,
    ) -> anyhow::Result<Self> {
        let size = Vector2::new(w as f64, h as f64) * resolution;
        let middle = corner * nalgebra::Point2::from(size / 2.0);
        let turned = corner.rotation.angle().abs() > 1e-6;
        // A turned grid needs room for its diagonal.
        let span = if turned { size.norm() } else { size.max() };
        let side = GridMap::side_for(span + 2.0 * MARGIN);
        let mut map = GridMap::square([middle.x, middle.y], side);
        if !turned {
            // The cells line up with the grid's corner, so a saved map comes
            // back in the same cells.
            let origin = corner.translation.vector;
            for i in 0..2 {
                let cells = ((origin[i] - map.origin[i]) / CELL).round();
                map.origin[i] = origin[i] - cells * CELL;
            }
        }
        // Several points per grid cell when they are larger than the cells,
        // and more when turned, so that walls keep no gaps.
        let parts = (resolution / CELL).ceil().max(1.0) as usize + usize::from(turned);
        // Known cells that do not fit on the map.
        let mut lost = 0;
        for row in 0..h {
            for col in 0..w {
                let Some(is_wall) = wall(col, row) else {
                    continue;
                };
                let mut outside = false;
                for i in 0..parts {
                    for j in 0..parts {
                        let local = nalgebra::Point2::new(
                            (col as f64 + (i as f64 + 0.5) / parts as f64) * resolution,
                            (row as f64 + (j as f64 + 0.5) / parts as f64) * resolution,
                        );
                        let p = corner * local;
                        let Some(c) = map.cell([p.x, p.y]) else {
                            outside = true;
                            continue;
                        };
                        if is_wall {
                            map.mark_wall(c, p.coords);
                        } else if map.cells[c.1 * side + c.0] == 0 {
                            map.cells[c.1 * side + c.0] = LOADED_FREE;
                        }
                    }
                }
                lost += usize::from(outside);
            }
        }
        let most = MOST_CELLS as f64 * CELL;
        ensure!(
            lost == 0,
            "the map is {:.0} m x {:.0} m, but maps here reach only {most:.0} m x {most:.0} m \
             around their middle: {lost} of its cells would be lost",
            size.x,
            size.y
        );
        // The walls of a map are where they are.
        for (_, hits) in map.walls.values_mut() {
            *hits = WALL_HITS;
        }
        // It moved, and walls were put on it directly.
        map.changed();
        Ok(map)
    }

    fn mark_wall(&mut self, c: Cell, at: Vector2<f64>) {
        self.cells[c.1 * self.side + c.0] = LIMIT;
        let (mean, hits) = self.walls.entry(c).or_insert((Vector2::zeros(), 0));
        *hits += 1;
        *mean += (at - *mean) / f64::from(*hits);
        self.use_row(c.1);
    }

    /// Where the robot stands, judged from one scan. `points` are the laser's
    /// hits in the robot's frame.
    pub fn find(&self, points: &[Vector2<f64>]) -> Found {
        let Some(field) = Field::of(self) else {
            return Found::Unsure;
        };
        if points.len() < 20 {
            return Found::Unsure;
        }
        let few: Vec<_> = points
            .iter()
            .step_by(points.len() / 60 + 1)
            .copied()
            .collect();

        // Every free place, and every heading in 5 degree steps.
        let free: Vec<Cell> = (field.y.clone())
            .flat_map(|y| field.x.clone().map(move |x| (x, y)))
            .filter(|&(x, y)| self.cells[y * self.side + x] < 0)
            .collect();
        let stride = if free.len() > 120_000 { 4 } else { 2 };
        let headings: Vec<(f64, Vec<Vector2<f64>>)> = (0..72)
            .map(|i| {
                let yaw = f64::from(i) * 5f64.to_radians();
                let turn = nalgebra::Rotation2::new(yaw);
                (yaw, few.iter().map(|p| turn * p / CELL).collect())
            })
            .collect();
        let mut best: BinaryHeap<Reverse<Ranked>> = BinaryHeap::new();
        for &(x, y) in free
            .iter()
            .filter(|(x, y)| x % stride == 0 && y % stride == 0)
        {
            let [cx, cy] = self.center((x, y));
            let at = Vector2::new((cx - self.origin[0]) / CELL, (cy - self.origin[1]) / CELL);
            for (yaw, turned) in &headings {
                let least = match best.peek() {
                    Some(Reverse(Ranked(least, _))) if best.len() >= KEEP => *least,
                    _ => f64::NEG_INFINITY,
                };
                // One that cannot beat the worst kept is still pushed and
                // taken out again, with a score below every other: the heap
                // then ends up just as it would with its full score.
                let score = score(&field, at, turned, least).unwrap_or(f64::NEG_INFINITY);
                best.push(Reverse(Ranked(score, [cx, cy, *yaw])));
                if best.len() > KEEP {
                    best.pop();
                }
            }
        }

        // Laid over the walls exactly, every candidate says how well it fits.
        let loose = Isometry2::new(Vector2::new(2.0, 0.0), 0.5);
        let mut fits: Vec<(f64, Isometry2<f64>)> = best
            .into_iter()
            .map(|Reverse(Ranked(_, [x, y, yaw]))| {
                let mut at = Isometry2::new(Vector2::new(x, y), yaw);
                for _ in 0..4 {
                    match align(self, points, at, loose) {
                        Some(better) => at = better,
                        None => break,
                    }
                }
                (field.fit(self, points, &at), at)
            })
            .collect();
        fits.sort_by(|a, b| b.0.total_cmp(&a.0));
        let Some(&(score, at)) = fits.first() else {
            return Found::Unsure;
        };
        let elsewhere = fits.iter().find(|(_, other)| {
            let apart = (other.translation.vector - at.translation.vector).norm();
            let turned = (at.rotation.inverse() * other.rotation).angle().abs();
            apart > 0.5 || turned > 0.35
        });
        // Another place must miss clearly more points: a few on a small
        // pillar tell a room from its mirror image.
        let missed = 1.0 - score;
        let clear = elsewhere.is_none_or(|(second, _)| 1.0 - second > 2.0 * missed + 0.03);
        if score > 0.6 && clear {
            Found::At(at)
        } else {
            Found::Unsure
        }
    }
}

/// How many of the best places `find` lays over the walls exactly.
const KEEP: usize = 40;

/// How well the points, turned and in cells, lie on the walls when the robot
/// is at `at`: the sum of `near` over them, added up in their order. None as
/// soon as the sum cannot get above `least` any more, as each point adds at
/// most 1.
fn score(field: &Field, at: Vector2<f64>, turned: &[Vector2<f64>], least: f64) -> Option<f64> {
    let mut sum = 0.0;
    for (i, p) in turned.iter().enumerate() {
        sum += field.near(at + p);
        // With room for rounding.
        let left = (turned.len() - i - 1) as f64;
        if sum + left + 1e-6 < least {
            return None;
        }
    }
    Some(sum)
}

/// A score with a place, ordered by the score.
struct Ranked(f64, [f64; 3]);

impl PartialEq for Ranked {
    fn eq(&self, other: &Self) -> bool {
        self.0 == other.0
    }
}
impl Eq for Ranked {}
impl PartialOrd for Ranked {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for Ranked {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&other.0)
    }
}

/// How far every cell around the walls is from the nearest one, in cells.
struct Field {
    x: std::ops::Range<usize>,
    y: std::ops::Range<usize>,
    distance: Vec<u8>,
}

impl Field {
    fn of(map: &GridMap) -> Option<Self> {
        let walls: Vec<Cell> = map
            .walls
            .keys()
            .filter(|c| map.cells[c.1 * map.side + c.0] >= OCCUPIED)
            .copied()
            .collect();
        let x0 = walls.iter().map(|c| c.0).min()?.saturating_sub(10);
        let y0 = walls.iter().map(|c| c.1).min()?.saturating_sub(10);
        let x1 = (walls.iter().map(|c| c.0).max()? + 11).min(map.side);
        let y1 = (walls.iter().map(|c| c.1).max()? + 11).min(map.side);
        let w = x1 - x0;
        let mut d = vec![u8::MAX; w * (y1 - y0)];
        for c in &walls {
            d[(c.1 - y0) * w + c.0 - x0] = 0;
        }
        // Two passes over the cells, 2 per step and 3 diagonally.
        let n = d.len();
        for i in 0..n {
            let (x, y) = (i % w, i / w);
            let mut v = d[i];
            if x > 0 {
                v = v.min(d[i - 1].saturating_add(2));
            }
            if y > 0 {
                v = v.min(d[i - w].saturating_add(2));
                if x > 0 {
                    v = v.min(d[i - w - 1].saturating_add(3));
                }
                if x + 1 < w {
                    v = v.min(d[i - w + 1].saturating_add(3));
                }
            }
            d[i] = v;
        }
        for i in (0..n).rev() {
            let x = i % w;
            let mut v = d[i];
            if x + 1 < w {
                v = v.min(d[i + 1].saturating_add(2));
            }
            if i + w < n {
                v = v.min(d[i + w].saturating_add(2));
                if x + 1 < w {
                    v = v.min(d[i + w + 1].saturating_add(3));
                }
                if x > 0 {
                    v = v.min(d[i + w - 1].saturating_add(3));
                }
            }
            d[i] = v;
        }
        Some(Self {
            x: x0..x1,
            y: y0..y1,
            distance: d,
        })
    }

    /// Half the distance to the nearest wall in cells, at a point in cells.
    fn half_cells(&self, p: Vector2<f64>) -> Option<u8> {
        let (x, y) = (p.x.floor(), p.y.floor());
        if x < self.x.start as f64 || y < self.y.start as f64 {
            return None;
        }
        let (x, y) = (x as usize, y as usize);
        (self.x.contains(&x) && self.y.contains(&y)).then(|| {
            let w = self.x.len();
            self.distance[(y - self.y.start) * w + x - self.x.start]
        })
    }

    /// 1 on a wall, 0 from 30 cm away.
    fn near(&self, p: Vector2<f64>) -> f64 {
        self.half_cells(p)
            .map_or(0.0, |d| (1.0 - f64::from(d) / 6.0).max(0.0))
    }

    /// The share of the points that lie on a wall when the robot is at `at`.
    fn fit(&self, map: &GridMap, points: &[Vector2<f64>], at: &Isometry2<f64>) -> f64 {
        let on = points
            .iter()
            .filter(|p| {
                let w = at * nalgebra::Point2::from(**p);
                let cell = Vector2::new((w.x - map.origin[0]) / CELL, (w.y - map.origin[1]) / CELL);
                self.half_cells(cell).is_some_and(|d| d <= 2)
            })
            .count();
        on as f64 / points.len() as f64
    }
}

/// Width, height, and one byte per pixel, from the first row down.
fn read_pgm(bytes: &[u8]) -> anyhow::Result<(usize, usize, Vec<u8>)> {
    let binary = match bytes.get(..2) {
        Some(b"P5") => true,
        Some(b"P2") => false,
        _ => bail!("not a PGM image"),
    };
    // The header: three numbers after the magic, with comments in between.
    let mut at = 2;
    let mut numbers = Vec::new();
    while numbers.len() < 3 {
        while at < bytes.len() && bytes[at].is_ascii_whitespace() {
            at += 1;
        }
        if bytes.get(at) == Some(&b'#') {
            while at < bytes.len() && bytes[at] != b'\n' {
                at += 1;
            }
            continue;
        }
        let start = at;
        while at < bytes.len() && bytes[at].is_ascii_digit() {
            at += 1;
        }
        ensure!(at > start, "a broken PGM header");
        numbers.push(std::str::from_utf8(&bytes[start..at])?.parse::<usize>()?);
    }
    let [w, h, max] = [numbers[0], numbers[1], numbers[2]];
    ensure!(max > 0 && max < 256, "only 8-bit PGM images are supported");
    let count = w.checked_mul(h).context("the PGM image is too large")?;
    // Pixels above the image's own maximum count as white.
    let scale = |v: usize| (v.min(max) * 255 / max) as u8;
    let pixels: Vec<u8> = if binary {
        let data = (at + 1)
            .checked_add(count)
            .and_then(|end| bytes.get(at + 1..end))
            .context("the PGM image is cut off")?;
        data.iter().map(|v| scale(usize::from(*v))).collect()
    } else {
        std::str::from_utf8(&bytes[at..])?
            .split_whitespace()
            .take(count)
            .map(|v| v.parse().map(scale))
            .collect::<Result<_, _>>()?
    };
    ensure!(pixels.len() == count, "the PGM image is cut off");
    Ok((w, h, pixels))
}

#[cfg(test)]
mod tests {
    use super::*;

    type Segment = [[f64; 2]; 2];

    /// A room of 8 m x 6 m with a pillar.
    const ROOM: [Segment; 7] = [
        [[-4.0, -3.0], [4.0, -3.0]],
        [[4.0, -3.0], [4.0, 3.0]],
        [[4.0, 3.0], [-4.0, 3.0]],
        [[-4.0, 3.0], [-4.0, -3.0]],
        [[1.0, 1.0], [1.6, 1.0]],
        [[1.6, 1.0], [1.6, 2.0]],
        [[1.0, 1.0], [1.0, 2.0]],
    ];

    /// What a scanner at `at` sees: the nearest hit of each ray, in its frame.
    fn scan(walls: &[Segment], at: &Isometry2<f64>) -> Vec<Vector2<f64>> {
        let from = at.translation.vector;
        (0..360)
            .filter_map(|i| {
                let dir = at.rotation
                    * Vector2::new(
                        f64::from(i).to_radians().cos(),
                        f64::from(i).to_radians().sin(),
                    );
                walls
                    .iter()
                    .filter_map(|[a, b]| {
                        let (a, b) = (Vector2::from(*a), Vector2::from(*b));
                        let along = b - a;
                        let d = dir.perp(&along);
                        if d.abs() < 1e-9 {
                            return None;
                        }
                        let r = (a - from).perp(&along) / d;
                        let s = (a - from).perp(&dir) / d;
                        (r > 0.05 && (0.0..=1.0).contains(&s)).then_some(r)
                    })
                    .min_by(f64::total_cmp)
                    .map(|r| at.rotation.inverse() * (dir * r))
            })
            .collect()
    }

    /// The map a robot draws while it looks around from a few places.
    fn map_of(walls: &[Segment]) -> GridMap {
        let mut map = GridMap::around([0.0, 0.0]);
        for place in [
            [0.0, 0.0],
            [-2.5, -1.5],
            [2.5, 1.5],
            [2.5, -1.5],
            [-2.5, 1.5],
        ] {
            let at = Isometry2::new(Vector2::from(place), 0.0);
            for _ in 0..3 {
                map.begin_scan(1f64.to_radians());
                for p in scan(walls, &at) {
                    let hit = at * nalgebra::Point2::from(p);
                    map.add_ray(place, [hit.x, hit.y], true);
                }
            }
        }
        map
    }

    #[test]
    fn a_saved_map_comes_back() {
        let map = map_of(&ROOM);
        let dir = std::env::temp_dir().join(format!("robo-map-{}", std::process::id()));
        let file = dir.join("room.yaml");
        map.save(&file).unwrap();
        let back = GridMap::load(&file).unwrap();
        let walls = |m: &GridMap| {
            let mut w: Vec<_> = m
                .occupied()
                .map(|p| [(p[0] * 10.0).floor() as i32, (p[1] * 10.0).floor() as i32])
                .collect();
            w.sort();
            w
        };
        assert_eq!(walls(&map), walls(&back));
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn finds_where_it_stands() {
        let map = map_of(&ROOM);
        for truth in [
            Isometry2::new(Vector2::new(-2.3, 1.1), 2.0),
            Isometry2::new(Vector2::new(2.7, -1.8), -0.6),
        ] {
            let Found::At(at) = map.find(&scan(&ROOM, &truth)) else {
                panic!("not found at {truth}");
            };
            assert!(
                (at.translation.vector - truth.translation.vector).norm() < 0.1,
                "{at} instead of {truth}"
            );
            assert!((at.rotation.inverse() * truth.rotation).angle().abs() < 0.05);
        }
    }

    #[test]
    fn says_so_when_two_places_look_the_same() {
        let map = map_of(&ROOM[..4]);
        let truth = Isometry2::new(Vector2::new(-2.0, 1.0), 0.3);
        assert_eq!(map.find(&scan(&ROOM[..4], &truth)), Found::Unsure);
    }

    /// A room of 4 m x 3 m as ROS sends it, in cells of 5 cm: walls around,
    /// free inside, and an unknown corner.
    fn grid() -> OccupancyGrid {
        let (w, h) = (80u32, 60u32);
        let data = (0..h)
            .flat_map(|row| (0..w).map(move |col| (col, row)))
            .map(|(col, row)| match (col, row) {
                (0, _) | (_, 0) => 100,
                _ if col == w - 1 || row == h - 1 => 100,
                _ if col > 60 && row > 40 => -1,
                _ => 0,
            })
            .collect();
        OccupancyGrid {
            info: robo_msgs::MapMetaData {
                resolution: 0.05,
                width: w,
                height: h,
                origin: robo_msgs::Pose {
                    position: [-2.0, -1.5, 0.0],
                    orientation: [0.0, 0.0, 0.0, 1.0],
                },
                ..Default::default()
            },
            data,
            ..Default::default()
        }
    }

    /// Points along the walls of `grid`, in its own frame.
    fn walls_of_grid() -> Vec<nalgebra::Point2<f64>> {
        (0..80)
            .flat_map(|i| {
                let x = -2.0 + 0.025 + f64::from(i) * 0.05;
                [[x, -1.475], [x, 1.475]]
            })
            .chain((0..60).flat_map(|i| {
                let y = -1.5 + 0.025 + f64::from(i) * 0.05;
                [[-1.975, y], [1.975, y]]
            }))
            .map(|[x, y]| nalgebra::Point2::new(x, y))
            .collect()
    }

    fn value(map: &GridMap, p: nalgebra::Point2<f64>) -> i8 {
        let c = map.cell([p.x, p.y]).unwrap();
        map.cells[c.1 * map.side + c.0]
    }

    #[test]
    fn a_robots_map_becomes_the_brains() {
        for place in [
            Isometry2::identity(),
            Isometry2::new(Vector2::new(5.0, -3.0), 1.0),
        ] {
            let map = GridMap::from_grid(&grid(), place).unwrap();
            // Every wall is there, without gaps, also when turned.
            for p in walls_of_grid() {
                assert!(value(&map, place * p) >= OCCUPIED, "{place:?} {p}");
            }
            // Only the walls are walls.
            for p in map.occupied() {
                let local = place.inverse() * nalgebra::Point2::from(p);
                let edge = (2.0 - local.x.abs()).min(1.5 - local.y.abs());
                assert!(edge < 0.2, "{place:?} {local}");
            }
            // Free inside, unknown where the robot has not looked.
            let at = |x, y| value(&map, place * nalgebra::Point2::new(x, y));
            assert_eq!(at(0.0, 0.0), LOADED_FREE);
            assert_eq!(at(1.5, 1.2), 0);
        }
        let mut broken = grid();
        broken.data.pop();
        assert!(GridMap::from_grid(&broken, Isometry2::identity()).is_err());
    }

    #[test]
    fn a_map_larger_than_maps_reach_is_an_error() {
        // 300 m x 10 m of walls, in cells of 1 m.
        let mut big = grid();
        big.info.resolution = 1.0;
        (big.info.width, big.info.height) = (300, 10);
        big.data = vec![100; 3000];
        let Err(e) = GridMap::from_grid(&big, Isometry2::identity()) else {
            panic!("no error");
        };
        assert!(e.to_string().contains("200 m"), "{e}");
    }

    #[test]
    fn a_map_larger_than_80_m_fits_in_a_larger_grid() {
        // 150 m x 10 m, walls all around, in cells of 1 m.
        let mut long = grid();
        long.info.resolution = 1.0;
        (long.info.width, long.info.height) = (150, 10);
        long.info.origin.position = [0.0; 3];
        long.data = (0..1500)
            .map(|i| {
                let (x, y) = (i % 150, i / 150);
                let edge = x == 0 || x == 149 || y == 0 || y == 9;
                if edge { 100 } else { 0 }
            })
            .collect();
        let map = GridMap::from_grid(&long, Isometry2::identity()).unwrap();
        assert!(map.reach() > 150.0);
        // Both ends are walls, and the middle is free.
        let at = |x: f64, y: f64| value(&map, nalgebra::Point2::new(x, y));
        assert!(at(0.5, 5.0) >= OCCUPIED && at(149.5, 5.0) >= OCCUPIED);
        assert_eq!(at(75.0, 5.0), LOADED_FREE);
    }

    #[test]
    fn broken_pgm_images_are_errors_and_bright_pixels_are_white() {
        assert!(read_pgm(b"P5\n99999999999 99999999999\n255\n").is_err());
        assert!(read_pgm(b"P5\n4 4\n255\nab").is_err());
        let (_, _, pixels) = read_pgm(b"P2\n2 1\n100\n50 200\n").unwrap();
        assert_eq!(pixels, [127, 255]);
    }
}
