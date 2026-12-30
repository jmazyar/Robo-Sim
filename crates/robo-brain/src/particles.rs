//! Finds where the robot is with many guesses at once, as AMCL does. Every
//! particle is one guess. They move as odometry says, each with an error of
//! its own; those whose view of the walls fits the map gain weight; then the
//! likely ones are copied and the unlikely ones dropped. When the scans fit
//! much worse than they used to, some guesses start anew at random free
//! places, so that a robot that was carried away finds itself again.

use crate::grid::{CELL, GridMap, OCCUPIED};
use nalgebra::{Isometry2, Point2, Vector2};
use std::collections::HashMap;
use std::f64::consts::PI;
use std::ops::Range;

/// How many guesses it keeps once it knows roughly where it is.
const COUNT: usize = 300;
/// How many it starts with when it does not know at all.
const EVERYWHERE: usize = 3000;
/// Guesses that spread more than this, in metres, are still searching.
const SEARCHING: f64 = 1.0;
/// How far the guesses spread around where the robot was put: m and rad.
const SPREAD: [f64; 2] = [0.1, 0.05];
/// The error of odometry, as AMCL's alpha1 to alpha4: of a turn per rad
/// turned, of a turn per metre driven, of the way per metre, and of the way
/// per rad.
const ALPHA: [f64; 4] = [0.2, 0.2, 0.2, 0.2];
/// How far a laser point may be from a wall and still fit well, in metres.
const SIGMA: f64 = 0.1;
/// The share of points that hit something that is not on the map.
const STRAY: f64 = 0.2;
/// How many points of a scan are weighed.
const POINTS: usize = 60;
/// Neighbouring points err alike, so a scan counts as this many points that
/// are independent of each other.
const INDEPENDENT: f64 = 10.0;
/// After this much way or turn, in m or rad, the guesses are weighed again.
const MOVED: f64 = 0.05;
/// How fast the long and the short average of the fit follow it.
const SLOW: f64 = 0.02;
const FAST: f64 = 0.3;
/// The most guesses that start anew at once, as a share.
const MOST_FRESH: f64 = 0.5;
/// The guesses spread no more than this, in metres, once it knows where it
/// is.
const SETTLED: f64 = 0.25;
/// Guesses this close together count as one place, in metres.
const TOGETHER: f64 = 0.5;
/// The walls near the guesses are worked out this much farther around them
/// than the scan reaches, in metres.
const SPARE: f64 = 1.0;

pub struct Particles {
    /// x, y, heading and weight.
    all: Vec<[f64; 4]>,
    seed: u64,
    /// Way and turn since the guesses were last weighed.
    moved: [f64; 2],
    weighed: bool,
    /// The long and the short average of how well the scans fit, as AMCL's
    /// w_slow and w_fast.
    slow: f64,
    fast: f64,
    /// Free places for new guesses, and how many more times they are used
    /// before they are looked up again.
    free: Vec<[f64; 2]>,
    stale: u32,
    /// The walls near every cell around the guesses, on the map that they
    /// were last weighed on.
    near: Option<NearWalls>,
}

impl Particles {
    fn empty() -> Self {
        Self {
            all: Vec::new(),
            // A fixed random sequence: the same run gives the same guesses.
            seed: 7,
            moved: [0.0; 2],
            weighed: false,
            slow: 0.0,
            fast: 0.0,
            free: Vec::new(),
            stale: 0,
            near: None,
        }
    }

    /// Guesses around `at`, where the robot was put or thinks it is.
    pub fn around(at: Isometry2<f64>) -> Self {
        let mut p = Self::empty();
        let [x, y] = [at.translation.x, at.translation.y];
        let yaw = at.rotation.angle();
        for _ in 0..COUNT {
            let g = [p.gauss(), p.gauss(), p.gauss()];
            let [d, a] = SPREAD;
            let w = 1.0 / COUNT as f64;
            let guess = [x + d * g[0], y + d * g[1], wrap(yaw + a * g[2]), w];
            p.all.push(guess);
        }
        p
    }

    /// Guesses everywhere on the map that is free, facing every way. On a map
    /// without free space, around `fallback`.
    pub fn everywhere(map: &GridMap, fallback: Isometry2<f64>) -> Self {
        let mut p = Self::empty();
        p.free = free_places(map);
        if p.free.is_empty() {
            return Self::around(fallback);
        }
        for _ in 0..EVERYWHERE {
            if let Some(guess) = p.anywhere(1.0 / EVERYWHERE as f64) {
                p.all.push(guess);
            }
        }
        p
    }

    /// The guesses: x, y, heading in rad, and weight.
    pub fn all(&self) -> &[[f64; 4]] {
        &self.all
    }

    /// Moves the guesses by `moved`, what odometry measured since the last
    /// time, and weighs them with `points`, the laser's hits in the robot's
    /// frame, once the robot has moved enough.
    pub fn update(&mut self, map: &GridMap, points: &[Vector2<f64>], moved: Isometry2<f64>) {
        self.drive(moved);
        self.moved[0] += moved.translation.vector.norm();
        self.moved[1] += moved.rotation.angle().abs();
        if self.weighed && self.moved[0] < MOVED && self.moved[1] < MOVED {
            return;
        }
        if self.weigh(map, points) {
            self.moved = [0.0; 2];
            self.weighed = true;
            self.resample(map);
        }
    }

    /// Where the robot most likely is: the middle of the place where most
    /// guesses are.
    pub fn estimate(&self) -> Isometry2<f64> {
        let close = |a: &[f64; 4], b: &[f64; 4]| (a[0] - b[0]).hypot(a[1] - b[1]) < TOGETHER;
        // Guesses by squares as wide as `TOGETHER`: those close to a guess
        // are in its square or the eight around it.
        let square = |p: &[f64; 4]| {
            let side = |v: f64| (v / TOGETHER).floor() as i64;
            (side(p[0]), side(p[1]))
        };
        let mut squares: HashMap<(i64, i64), Vec<&[f64; 4]>> = HashMap::new();
        for p in &self.all {
            squares.entry(square(p)).or_default().push(p);
        }
        let crowd = |a: &[f64; 4]| {
            let (x, y) = square(a);
            let mut count = 0;
            for dy in -1..=1 {
                for dx in -1..=1 {
                    let at = (x.saturating_add(dx), y.saturating_add(dy));
                    if let Some(near) = squares.get(&at) {
                        count += near.iter().filter(|b| close(a, b)).count();
                    }
                }
            }
            count
        };
        // Only some guesses are counted around, while they are many.
        let step = self.all.len() / COUNT + 1;
        let Some(centre) = (self.all.iter()).step_by(step).max_by_key(|a| crowd(a)) else {
            return Isometry2::identity();
        };
        let (mut x, mut y, mut cos, mut sin, mut weight) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for p in self.all.iter().filter(|p| close(centre, p)) {
            x += p[3] * p[0];
            y += p[3] * p[1];
            cos += p[3] * p[2].cos();
            sin += p[3] * p[2].sin();
            weight += p[3];
        }
        if weight <= 0.0 {
            return Isometry2::identity();
        }
        Isometry2::new(Vector2::new(x / weight, y / weight), sin.atan2(cos))
    }

    /// Whether the guesses agree on where the robot is.
    pub fn settled(&self) -> bool {
        self.spread() < SETTLED
    }

    /// How far the guesses are from their middle, in metres: the root of the
    /// mean square.
    fn spread(&self) -> f64 {
        let n = self.all.len().max(1) as f64;
        let x = self.all.iter().map(|p| p[0]).sum::<f64>() / n;
        let y = self.all.iter().map(|p| p[1]).sum::<f64>() / n;
        let square: f64 = (self.all.iter())
            .map(|p| (p[0] - x).powi(2) + (p[1] - y).powi(2))
            .sum();
        (square / n).sqrt()
    }

    /// Every guess moves as odometry says, with an error that grows with the
    /// way and the turn, as AMCL's "diff" model has it: a turn, a straight
    /// way, and another turn.
    fn drive(&mut self, moved: Isometry2<f64>) {
        let t = moved.translation.vector;
        let turn = moved.rotation.angle();
        if t.norm() < 1e-6 && turn.abs() < 1e-6 {
            return;
        }
        // Backwards is a way below 0, not a half turn.
        let back = if t.x < 0.0 { -1.0 } else { 1.0 };
        let way = back * t.norm();
        let first = if t.norm() > 0.01 {
            (back * t.y).atan2(back * t.x)
        } else {
            0.0
        };
        let second = wrap(turn - first);
        let [a1, a2, a3, a4] = ALPHA;
        let sd = [
            a1 * first.abs() + a2 * way.abs(),
            a3 * way.abs() + a4 * (first.abs() + second.abs()),
            a1 * second.abs() + a2 * way.abs(),
        ];
        let mut all = std::mem::take(&mut self.all);
        for p in &mut all {
            let heading = p[2] + first + sd[0] * self.gauss();
            let way = way + sd[1] * self.gauss();
            p[0] += way * heading.cos();
            p[1] += way * heading.sin();
            p[2] = wrap(heading + second + sd[2] * self.gauss());
        }
        self.all = all;
    }

    /// Weighs every guess by how well the points fit the walls from there.
    /// False if there was nothing to weigh with.
    fn weigh(&mut self, map: &GridMap, points: &[Vector2<f64>]) -> bool {
        let every = points.len() / POINTS + 1;
        let few: Vec<_> = points.iter().step_by(every).collect();
        if few.is_empty() || self.all.is_empty() {
            return false;
        }
        let n = few.len() as f64;
        // Every point lands within this many metres of some guess, and one
        // cell more for rounding.
        let reach = few.iter().map(|q| q.norm()).fold(0.0, f64::max) + CELL;
        let area = reachable(&self.all, map, reach);
        let stale = |near: &NearWalls| near.of != map.fine() || !near.covers(&area);
        if self.near.as_ref().is_some_and(stale) {
            self.near = None;
        }
        // Worked out for a little more, so that it lasts while the guesses
        // move on a map that does not change.
        let room = reachable(&self.all, map, reach + SPARE);
        let near = self.near.get_or_insert_with(|| NearWalls::of(map, room));
        let fits = |p: &[f64; 4]| -> f64 {
            let at = Isometry2::new(Vector2::new(p[0], p[1]), p[2]);
            (few.iter())
                .map(|q| {
                    let w = at * Point2::from(**q);
                    let d = near.distance([w.x, w.y]);
                    let near = (-0.5 * (d / SIGMA).powi(2)).exp();
                    (STRAY + (1.0 - STRAY) * near).ln()
                })
                .sum()
        };
        let logs: Vec<f64> = self.all.iter().map(fits).collect();
        let best = logs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        // How well the scan fits, per point and on average: a sudden drop
        // means that the robot is not where the guesses are.
        let fit = logs.iter().map(|l| (l / n).exp()).sum::<f64>() / logs.len() as f64;
        if self.slow <= 0.0 {
            (self.slow, self.fast) = (fit, fit);
        } else {
            self.slow += SLOW * (fit - self.slow);
            self.fast += FAST * (fit - self.fast);
        }
        let mut total = 0.0;
        for (p, l) in self.all.iter_mut().zip(&logs) {
            p[3] = ((l - best) * INDEPENDENT / n).exp();
            total += p[3];
        }
        for p in &mut self.all {
            p[3] /= total;
        }
        true
    }

    /// Low-variance resampling: draws guesses as likely as their weights,
    /// with one random number for all, so that none is lost by chance. Some
    /// start anew elsewhere, the more the worse the scans fit lately.
    fn resample(&mut self, map: &GridMap) {
        let count = if self.spread() > SEARCHING {
            self.all.len()
        } else {
            COUNT
        };
        let Some(&first) = self.all.first() else {
            return;
        };
        let start = self.uniform() / count as f64;
        let (mut i, mut sum) = (0, first[3]);
        let mut picked = Vec::with_capacity(count);
        for k in 0..count {
            let u = start + k as f64 / count as f64;
            while u > sum && i + 1 < self.all.len() {
                i += 1;
                sum += self.all[i][3];
            }
            picked.push(self.all[i]);
        }
        let fresh = if self.slow > 0.0 {
            (1.0 - self.fast / self.slow).clamp(0.0, MOST_FRESH)
        } else {
            0.0
        };
        if fresh > 0.0 {
            if self.stale == 0 {
                self.free = free_places(map);
                self.stale = 50;
            }
            self.stale -= 1;
            for p in &mut picked {
                if self.uniform() < fresh
                    && let Some(new) = self.anywhere(0.0)
                {
                    *p = new;
                }
            }
        }
        let w = 1.0 / picked.len() as f64;
        for p in &mut picked {
            p[3] = w;
        }
        self.all = picked;
    }

    /// A guess at a random free place, facing a random way, if the map has
    /// free places.
    fn anywhere(&mut self, weight: f64) -> Option<[f64; 4]> {
        if self.free.is_empty() {
            return None;
        }
        let i = ((self.uniform() * self.free.len() as f64) as usize).min(self.free.len() - 1);
        let [x, y] = self.free[i];
        let dx = (self.uniform() - 0.5) * CELL;
        let dy = (self.uniform() - 0.5) * CELL;
        let yaw = PI * (2.0 * self.uniform() - 1.0);
        Some([x + dx, y + dy, yaw, weight])
    }

    /// Between 0 and 1, never either.
    fn uniform(&mut self) -> f64 {
        self.seed = self
            .seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.seed >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }

    fn gauss(&mut self) -> f64 {
        (-2.0 * self.uniform().ln()).sqrt() * (2.0 * PI * self.uniform()).cos()
    }
}

/// The middles of the cells that the map has seen free.
fn free_places(map: &GridMap) -> Vec<[f64; 2]> {
    let mut out = Vec::new();
    let n = map.side;
    for y in map.rows.clone() {
        for x in 0..n {
            if map.cells[y * n + x] < 0 {
                out.push(map.center((x, y)));
            }
        }
    }
    out
}

/// The cells, x and y, that a point at most `reach` metres from a guess can
/// be in.
fn reachable(all: &[[f64; 4]], map: &GridMap, reach: f64) -> [Range<usize>; 2] {
    let span = |i: usize| {
        let low = all.iter().map(|p| p[i]).fold(f64::INFINITY, f64::min);
        let high = all.iter().map(|p| p[i]).fold(f64::NEG_INFINITY, f64::max);
        let n = map.side;
        let cell = |v: f64| ((v - map.origin[i]) / CELL).floor().clamp(0.0, n as f64) as usize;
        cell(low - reach)..(cell(high + reach) + 1).min(n)
    };
    [span(0), span(1)]
}

/// The walls within two cells of every cell of a part of a map, worked out
/// once for each version of it, so that weighing looks up one cell per point
/// instead of 25. Walls that cannot be the nearest from anywhere in the cell
/// are left out. Only the part where the scan's points can land is worked
/// out, so that it takes no longer on a bigger map.
struct NearWalls {
    /// `GridMap::fine` of the map.
    of: u64,
    /// The cells, x and y, that it was worked out for.
    area: [Range<usize>; 2],
    origin: [f64; 2],
    /// The cells that have walls near.
    x: Range<usize>,
    y: Range<usize>,
    /// Where in `walls` the walls of each cell begin, row by row, and where
    /// the last ones end.
    starts: Vec<u32>,
    walls: Vec<[f64; 2]>,
}

impl NearWalls {
    /// For the cells in `area`, x and y.
    fn of(map: &GridMap, area: [Range<usize>; 2]) -> Self {
        let n = map.side;
        let low = |v: usize| v.saturating_sub(2);
        let high = |v: usize| (v + 3).min(n);
        // The walls within two cells of `area`, and where each is within its
        // cell, if that is known.
        let around = |r: &Range<usize>| low(r.start)..(r.end + 2).min(n);
        let (wx, wy) = (around(&area[0]), around(&area[1]));
        let rows = wy.start.max(map.rows.start)..wy.end.min(map.rows.end);
        let walls: Vec<((usize, usize), [f64; 2])> = rows
            .flat_map(|y| wx.clone().map(move |x| (x, y)))
            .filter(|&(x, y)| map.cells[y * n + x] >= OCCUPIED)
            .map(|c| match map.walls.get(&c) {
                Some((mean, _)) => (c, [mean.x, mean.y]),
                None => (c, map.center(c)),
            })
            .collect();
        let x0 = walls.iter().map(|w| low(w.0.0)).min().unwrap_or(0);
        let x1 = walls.iter().map(|w| high(w.0.0)).max().unwrap_or(0);
        let y0 = walls.iter().map(|w| low(w.0.1)).min().unwrap_or(0);
        let y1 = walls.iter().map(|w| high(w.0.1)).max().unwrap_or(0);
        // Only the cells of `area`.
        let (x0, y0) = (x0.max(area[0].start), y0.max(area[1].start));
        let (x1, y1) = (x1.min(area[0].end).max(x0), y1.min(area[1].end).max(y0));
        let width = x1 - x0;
        // Every wall in each cell within two of its own.
        let mut pairs: Vec<(u32, [f64; 2])> = Vec::with_capacity(25 * walls.len());
        for &((cx, cy), at) in &walls {
            for y in low(cy).max(y0)..high(cy).min(y1) {
                for x in low(cx).max(x0)..high(cx).min(x1) {
                    pairs.push((((y - y0) * width + x - x0) as u32, at));
                }
            }
        }
        pairs.sort_by_key(|pair| pair.0);
        let cells = width * (y1 - y0);
        let mut starts = Vec::with_capacity(cells + 1);
        let mut kept: Vec<[f64; 2]> = Vec::new();
        // From anywhere in a cell, a wall is at most this much nearer or
        // farther than from its middle: half the cell's diagonal.
        let half = CELL * std::f64::consts::FRAC_1_SQRT_2;
        let mut next = 0;
        for i in 0..cells {
            starts.push(kept.len() as u32);
            let end = next + pairs[next..].partition_point(|pair| pair.0 as usize == i);
            let middle = map.center((x0 + i % width, y0 + i / width));
            let from_middle = |w: &[f64; 2]| (w[0] - middle[0]).hypot(w[1] - middle[1]);
            let these = &pairs[next..end];
            let least = these
                .iter()
                .map(|pair| from_middle(&pair.1))
                .fold(f64::INFINITY, f64::min);
            kept.extend(
                these
                    .iter()
                    .filter(|pair| from_middle(&pair.1) <= least + 2.0 * half + 1e-9)
                    .map(|pair| pair.1),
            );
            next = end;
        }
        starts.push(kept.len() as u32);
        Self {
            of: map.fine(),
            area,
            origin: map.origin,
            x: x0..x1,
            y: y0..y1,
            starts,
            walls: kept,
        }
    }

    /// Whether it was worked out for every cell of `area`.
    fn covers(&self, area: &[Range<usize>; 2]) -> bool {
        let within = |a: &Range<usize>, b: &Range<usize>| b.start <= a.start && a.end <= b.end;
        within(&area[0], &self.area[0]) && within(&area[1], &self.area[1])
    }

    /// How far `p` is from the nearest wall within two cells, in metres, as
    /// the map knows where walls are within their cells: infinite if none is
    /// that close.
    fn distance(&self, p: [f64; 2]) -> f64 {
        let x = (p[0] - self.origin[0]) / CELL;
        let y = (p[1] - self.origin[1]) / CELL;
        let inside = |v: f64, r: &Range<usize>| (r.start as f64..r.end as f64).contains(&v);
        if !inside(x, &self.x) || !inside(y, &self.y) {
            return f64::INFINITY;
        }
        let i = (y as usize - self.y.start) * self.x.len() + x as usize - self.x.start;
        let walls = &self.walls[self.starts[i] as usize..self.starts[i + 1] as usize];
        (walls.iter())
            .map(|[wx, wy]| (wx - p[0]).hypot(wy - p[1]))
            .fold(f64::INFINITY, f64::min)
    }
}

fn wrap(angle: f64) -> f64 {
    (angle + PI).rem_euclid(2.0 * PI) - PI
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The walls of a room of 8 m x 6 m, with a pillar, as a scanner at `at`
    /// sees them, in its frame.
    fn room(at: &Isometry2<f64>) -> Vec<Vector2<f64>> {
        let wall = |from: [f64; 2], to: [f64; 2]| {
            (0..60).map(move |i| {
                let s = (f64::from(i) + 0.5) / 60.0;
                Vector2::new(
                    from[0] + s * (to[0] - from[0]),
                    from[1] + s * (to[1] - from[1]),
                )
            })
        };
        wall([4.0, -3.0], [4.0, 3.0])
            .chain(wall([-4.0, -3.0], [-4.0, 3.0]))
            .chain(wall([-4.0, 3.0], [4.0, 3.0]))
            .chain(wall([-4.0, -3.0], [4.0, -3.0]))
            .chain(wall([2.0, 1.0], [2.0, 2.0]))
            .map(|p| at.inverse_transform_point(&p.into()).coords)
            .collect()
    }

    #[test]
    fn the_guesses_gather_where_the_robot_is() {
        let mut map = GridMap::around([0.0, 0.0]);
        for _ in 0..3 {
            for p in room(&Isometry2::identity()) {
                map.add_ray([0.0, 0.0], p.into(), true);
            }
        }
        let mut truth = Isometry2::new(Vector2::new(1.0, -0.5), 0.6);
        // Where it was put is a little off.
        let mut cloud = Particles::around(Isometry2::new(Vector2::new(1.12, -0.58), 0.65));
        let step = Isometry2::new(Vector2::new(0.06, 0.0), 0.02);
        for _ in 0..30 {
            truth *= step;
            cloud.update(&map, &room(&truth), step);
        }
        let at = cloud.estimate();
        let off = (at.translation.vector - truth.translation.vector).norm();
        let turned = (truth.rotation.inverse() * at.rotation).angle().abs();
        assert!(off < 0.08, "{off} m off");
        assert!(turned < 0.05, "{turned} rad off");
        assert!((cloud.all().iter().map(|p| p[3]).sum::<f64>() - 1.0).abs() < 1e-9);
    }

    /// A random number generator that is the same every run.
    fn random(seed: &mut u64) -> f64 {
        *seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (*seed >> 11) as f64 / (1u64 << 53) as f64
    }

    #[test]
    fn the_walls_near_each_cell_are_those_found_by_looking_around() {
        let mut map = GridMap::around([0.0, 0.0]);
        for p in room(&Isometry2::identity()) {
            map.add_ray([0.0, 0.0], p.into(), true);
        }
        map.block([0.5, 0.5]);
        // Every cell within two of `p`, as weighing looked them up before.
        let looking = |p: [f64; 2]| {
            let Some((cx, cy)) = map.cell(p) else {
                return f64::INFINITY;
            };
            let mut nearest = f64::INFINITY;
            let n = map.side;
            for y in cy.saturating_sub(2)..(cy + 3).min(n) {
                for x in cx.saturating_sub(2)..(cx + 3).min(n) {
                    if map.cells[y * n + x] >= crate::grid::OCCUPIED {
                        let [wx, wy] = match map.walls.get(&(x, y)) {
                            Some((mean, _)) => [mean.x, mean.y],
                            None => map.center((x, y)),
                        };
                        nearest = nearest.min((wx - p[0]).hypot(wy - p[1]));
                    }
                }
            }
            nearest
        };
        let near = NearWalls::of(&map, [0..map.side, 0..map.side]);
        // Worked out only where a scan of 2 m from a guess near a wall lands.
        let guess = [3.5, 2.0];
        let part = NearWalls::of(&map, reachable(&[[3.5, 2.0, 0.0, 1.0]], &map, 2.0));
        let mut seed = 3;
        for _ in 0..20000 {
            let p = [
                10.0 * random(&mut seed) - 5.0,
                8.0 * random(&mut seed) - 4.0,
            ];
            assert_eq!(near.distance(p), looking(p), "{p:?}");
            if (p[0] - guess[0]).hypot(p[1] - guess[1]) <= 2.0 {
                assert_eq!(part.distance(p), looking(p), "{p:?}");
            }
        }
    }

    #[test]
    fn the_estimate_is_where_most_guesses_are() {
        // Each guess counted around against every other, as it was before.
        let by_all = |all: &[[f64; 4]]| {
            let close = |a: &[f64; 4], b: &[f64; 4]| (a[0] - b[0]).hypot(a[1] - b[1]) < TOGETHER;
            let crowd = |a: &[f64; 4]| all.iter().filter(|b| close(a, b)).count();
            let step = all.len() / COUNT + 1;
            let centre = all.iter().step_by(step).max_by_key(|a| crowd(a)).unwrap();
            let (mut x, mut y, mut cos, mut sin, mut weight) = (0.0, 0.0, 0.0, 0.0, 0.0);
            for p in all.iter().filter(|p| close(centre, p)) {
                x += p[3] * p[0];
                y += p[3] * p[1];
                cos += p[3] * p[2].cos();
                sin += p[3] * p[2].sin();
                weight += p[3];
            }
            Isometry2::new(Vector2::new(x / weight, y / weight), sin.atan2(cos))
        };
        let mut seed = 11;
        for count in [5, 40, 300, 900] {
            let mut cloud = Particles::empty();
            for i in 0..count {
                // Three places, the first with the most guesses.
                let at = [[1.0, -2.0], [-3.0, 0.4], [0.2, 2.6]][i % 5 % 3];
                let spread = 0.6 * random(&mut seed);
                let x = at[0] + spread * (random(&mut seed) - 0.5);
                let y = at[1] + spread * (random(&mut seed) - 0.5);
                let guess = [x, y, random(&mut seed) - 0.5, random(&mut seed)];
                cloud.all.push(guess);
            }
            let (fast, slow) = (cloud.estimate(), by_all(&cloud.all));
            assert_eq!(fast.translation.vector, slow.translation.vector, "{count}");
            assert_eq!(fast.rotation.angle(), slow.rotation.angle(), "{count}");
        }
    }

    #[test]
    fn guesses_that_stand_still_stay() {
        let at = Isometry2::new(Vector2::new(2.0, 1.0), -0.3);
        let mut cloud = Particles::around(at);
        let before = cloud.all().to_vec();
        cloud.drive(Isometry2::identity());
        assert_eq!(cloud.all(), &before[..]);
        assert!(cloud.settled());
        let off = (cloud.estimate().translation.vector - at.translation.vector).norm();
        assert!(off < 0.05, "{off}");
    }
}
