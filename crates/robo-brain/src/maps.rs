//! Maps as files, in the format of ROS's map_server: a PGM image and a YAML
//! file. Maps that ROS tools such as slam_toolbox saved can be loaded too.
//! Also finds where on a map the robot stands.

use crate::grid::{CELL, Cell, GridMap, LIMIT, N, OCCUPIED, WALL_HITS};
use crate::localize::align;
use anyhow::{Context, bail, ensure};
use nalgebra::{Isometry2, Vector2};
use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::path::Path;

/// Evidence of free space in a loaded map: certain, but not so certain that
/// anything new in it counts as something that moves.
const LOADED_FREE: i8 = -60;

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
        let known = |x: usize, y: usize| self.cells[y * N + x] != 0;
        let (mut x0, mut y0, mut x1, mut y1) = (N, N, 0, 0);
        for y in 0..N {
            for x in 0..N {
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
                let c = self.cells[y * N + x];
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

        let size = [w as f64 * resolution, h as f64 * resolution];
        let mut map = GridMap::around([origin[0] + size[0] / 2.0, origin[1] + size[1] / 2.0]);
        // The cells line up with the image's corner, so a saved map comes back
        // in the same cells.
        for i in 0..2 {
            let cells = ((origin[i] - map.origin[i]) / CELL).round();
            map.origin[i] = origin[i] - cells * CELL;
        }
        // Several points per pixel when the pixels are larger than the cells.
        let parts = (resolution / CELL).ceil().max(1.0) as usize;
        for row in 0..h {
            for col in 0..w {
                let v = f64::from(pixels[row * w + col]) / 255.0;
                let darkness = if negate { v } else { 1.0 - v };
                let wall = darkness > occupied;
                if !wall && darkness >= free {
                    continue;
                }
                for i in 0..parts {
                    for j in 0..parts {
                        let x =
                            origin[0] + (col as f64 + (i as f64 + 0.5) / parts as f64) * resolution;
                        let y = origin[1]
                            + ((h - 1 - row) as f64 + (j as f64 + 0.5) / parts as f64) * resolution;
                        let Some(c) = map.cell([x, y]) else { continue };
                        if wall {
                            map.mark_wall(c, Vector2::new(x, y));
                        } else if map.cells[c.1 * N + c.0] == 0 {
                            map.cells[c.1 * N + c.0] = LOADED_FREE;
                        }
                    }
                }
            }
        }
        // The walls of a map are where they are.
        for (_, hits) in map.walls.values_mut() {
            *hits = WALL_HITS;
        }
        Ok(map)
    }

    fn mark_wall(&mut self, c: Cell, at: Vector2<f64>) {
        self.cells[c.1 * N + c.0] = LIMIT;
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
            .filter(|&(x, y)| self.cells[y * N + x] < 0)
            .collect();
        let stride = if free.len() > 120_000 { 4 } else { 2 };
        let headings: Vec<(f64, Vec<Vector2<f64>>)> = (0..72)
            .map(|i| {
                let yaw = f64::from(i) * 5f64.to_radians();
                let turn = nalgebra::Rotation2::new(yaw);
                (yaw, few.iter().map(|p| turn * p / CELL).collect())
            })
            .collect();
        let mut best = BinaryHeap::new();
        for &(x, y) in free
            .iter()
            .filter(|(x, y)| x % stride == 0 && y % stride == 0)
        {
            let [cx, cy] = self.center((x, y));
            let at = Vector2::new((cx - self.origin[0]) / CELL, (cy - self.origin[1]) / CELL);
            for (yaw, turned) in &headings {
                let score: f64 = turned.iter().map(|p| field.near(at + p)).sum();
                best.push(Reverse(Ranked(score, [cx, cy, *yaw])));
                if best.len() > 40 {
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
            .filter(|c| map.cells[c.1 * N + c.0] >= OCCUPIED)
            .copied()
            .collect();
        let x0 = walls.iter().map(|c| c.0).min()?.saturating_sub(10);
        let y0 = walls.iter().map(|c| c.1).min()?.saturating_sub(10);
        let x1 = (walls.iter().map(|c| c.0).max()? + 11).min(N);
        let y1 = (walls.iter().map(|c| c.1).max()? + 11).min(N);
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
    let scale = |v: usize| (v * 255 / max) as u8;
    let pixels: Vec<u8> = if binary {
        let data = bytes
            .get(at + 1..at + 1 + w * h)
            .context("the PGM image is cut off")?;
        data.iter().map(|v| scale(usize::from(*v))).collect()
    } else {
        std::str::from_utf8(&bytes[at..])?
            .split_whitespace()
            .take(w * h)
            .map(|v| v.parse().map(scale))
            .collect::<Result<_, _>>()?
    };
    ensure!(pixels.len() == w * h, "the PGM image is cut off");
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
}
