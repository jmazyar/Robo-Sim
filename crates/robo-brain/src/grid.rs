//! A map that the robot draws itself from laser scans, and A* on top of it.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

pub const CELL: f64 = 0.1;
/// Cells per side: the map covers 80 m x 80 m around the starting point.
const N: usize = 800;

const HIT: i8 = 30;
const MISS: i8 = -10;
const LIMIT: i8 = 100;
const OCCUPIED: i8 = 25;
/// Extra distance to walls that paths prefer, beyond the robot's radius.
const COMFORT: f64 = 0.3;
/// The same for things that move, such as people.
const MOVING_COMFORT: f64 = 1.2;
/// For how many scans something that moved is kept at that distance.
const MOVING_SCANS: u32 = 10;
/// Evidence of a cell that is certainly free.
const FREE: i8 = -90;

type Cell = (usize, usize);

pub struct GridMap {
    origin: [f64; 2],
    /// Evidence per cell: above `OCCUPIED` is a wall, 0 is unknown.
    cells: Vec<i8>,
    scans: u32,
    /// Cells where something appeared in free space, and in which scan.
    moving: Vec<(Cell, u32)>,
}

impl GridMap {
    pub fn around(center: [f64; 2]) -> Self {
        let half = N as f64 * CELL / 2.0;
        Self {
            origin: [center[0] - half, center[1] - half],
            cells: vec![0; N * N],
            scans: 0,
            moving: Vec::new(),
        }
    }

    /// Call this before adding the rays of a scan.
    pub fn begin_scan(&mut self) {
        self.scans += 1;
        let now = self.scans;
        self.moving.retain(|(_, seen)| now - seen < MOVING_SCANS);
    }

    pub fn cell(&self, p: [f64; 2]) -> Option<Cell> {
        let x = ((p[0] - self.origin[0]) / CELL).floor();
        let y = ((p[1] - self.origin[1]) / CELL).floor();
        let ok = |v: f64| v >= 0.0 && v < N as f64;
        (ok(x) && ok(y)).then_some((x as usize, y as usize))
    }

    fn center(&self, (x, y): Cell) -> [f64; 2] {
        [
            self.origin[0] + (x as f64 + 0.5) * CELL,
            self.origin[1] + (y as f64 + 0.5) * CELL,
        ]
    }

    fn add(&mut self, (x, y): Cell, delta: i8) {
        let c = &mut self.cells[y * N + x];
        *c = c.saturating_add(delta).clamp(-LIMIT, LIMIT);
    }

    /// Adds one laser ray: free space up to `to`, and a wall there if it hit.
    pub fn add_ray(&mut self, from: [f64; 2], to: [f64; 2], hit: bool) {
        let end = self.cell(to);
        let (dx, dy) = (to[0] - from[0], to[1] - from[1]);
        let steps = (dx.hypot(dy) / (CELL * 0.7)).ceil().max(1.0) as usize;
        let mut last = None;
        for i in 0..steps {
            let f = i as f64 / steps as f64;
            let c = self.cell([from[0] + f * dx, from[1] + f * dy]);
            if c != last
                && c != end
                && let Some(c) = c
            {
                self.add(c, MISS);
            }
            last = c;
        }
        if let (true, Some(c)) = (hit, end) {
            let before = self.cells[c.1 * N + c.0];
            if before <= FREE {
                self.moving.push((c, self.scans));
            }
            self.add(c, HIT);
            // Whatever is there now counts at once.
            let cell = &mut self.cells[c.1 * N + c.0];
            *cell = (*cell).max(OCCUPIED);
        }
    }

    /// Marks a place as occupied for good.
    pub fn block(&mut self, p: [f64; 2]) {
        if let Some((x, y)) = self.cell(p) {
            self.cells[y * N + x] = LIMIT;
        }
    }

    pub fn occupied(&self) -> impl Iterator<Item = [f64; 2]> + '_ {
        self.cells
            .iter()
            .enumerate()
            .filter(|(_, c)| **c >= OCCUPIED)
            .map(|(i, _)| self.center((i % N, i / N)))
    }

    /// Finds a path that keeps `radius` away from every known wall. Unknown
    /// space counts as free: the robot looks while it drives and plans again.
    pub fn plan(&self, from: [f64; 2], to: [f64; 2], radius: f64) -> Option<Vec<[f64; 2]>> {
        let (start, goal) = (self.cell(from)?, self.cell(to)?);
        let cost = self.cost_map(radius, start);
        if cost[goal.1 * N + goal.0] == u8::MAX {
            return None;
        }

        let h = |(x, y): Cell| {
            let (dx, dy) = (x.abs_diff(goal.0) as u32, y.abs_diff(goal.1) as u32);
            10 * dx.max(dy) + 4 * dx.min(dy)
        };
        let mut best = vec![u32::MAX; N * N];
        let mut parent = vec![u32::MAX; N * N];
        let mut open = BinaryHeap::new();
        best[start.1 * N + start.0] = 0;
        open.push(Reverse((h(start), 0u32, start)));
        while let Some(Reverse((_, g, c))) = open.pop() {
            let i = c.1 * N + c.0;
            if g > best[i] {
                continue;
            }
            if c == goal {
                let mut path = vec![to];
                let mut at = parent[i];
                while at != u32::MAX {
                    path.push(self.center((at as usize % N, at as usize / N)));
                    at = parent[at as usize];
                }
                path.reverse();
                return Some(path);
            }
            for (dx, dy, len) in [
                (1, 0, 10),
                (-1, 0, 10),
                (0, 1, 10),
                (0, -1, 10),
                (1, 1, 14),
                (1, -1, 14),
                (-1, 1, 14),
                (-1, -1, 14),
            ] {
                let (x, y) = (c.0 as i32 + dx, c.1 as i32 + dy);
                if x < 0 || y < 0 || x >= N as i32 || y >= N as i32 {
                    continue;
                }
                let j = y as usize * N + x as usize;
                if cost[j] == u8::MAX {
                    continue;
                }
                let g = g + len + cost[j] as u32;
                if g < best[j] {
                    best[j] = g;
                    parent[j] = i as u32;
                    let n = (x as usize, y as usize);
                    open.push(Reverse((g + h(n), g, n)));
                }
            }
        }
        None
    }

    /// 255 is forbidden; lower values make cells close to walls less attractive.
    fn cost_map(&self, radius: f64, start: Cell) -> Vec<u8> {
        let stamp = |comfort: f64, top: f64| {
            let reach = ((radius + comfort) / CELL).ceil() as i32;
            let mut stamp = Vec::new();
            for dy in -reach..=reach {
                for dx in -reach..=reach {
                    let d = (dx as f64).hypot(dy as f64) * CELL;
                    if d <= radius {
                        stamp.push((dx, dy, u8::MAX));
                    } else if d < radius + comfort {
                        let v = top * (1.0 - (d - radius) / comfort);
                        stamp.push((dx, dy, v as u8));
                    }
                }
            }
            stamp
        };
        let mut cost = vec![0u8; N * N];
        let mut apply = |(cx, cy): Cell, stamp: &[(i32, i32, u8)]| {
            for &(dx, dy, v) in stamp {
                let (x, y) = (cx as i32 + dx, cy as i32 + dy);
                if x >= 0 && y >= 0 && x < N as i32 && y < N as i32 {
                    let c = &mut cost[y as usize * N + x as usize];
                    *c = (*c).max(v);
                }
            }
        };
        let walls = stamp(COMFORT, 30.0);
        for (i, _) in (self.cells.iter().enumerate()).filter(|(_, c)| **c >= OCCUPIED) {
            apply((i % N, i / N), &walls);
        }
        let people = stamp(MOVING_COMFORT, 60.0);
        for (c, _) in &self.moving {
            if self.cells[c.1 * N + c.0] >= OCCUPIED {
                apply(*c, &people);
            }
        }
        // A robot that is already too close to a wall must be able to leave.
        let r = (radius / CELL).ceil() as i32;
        for y in (start.1 as i32 - r).max(0)..(start.1 as i32 + r + 1).min(N as i32) {
            for x in (start.0 as i32 - r).max(0)..(start.0 as i32 + r + 1).min(N as i32) {
                let i = y as usize * N + x as usize;
                if cost[i] == u8::MAX && self.cells[i] < OCCUPIED {
                    cost[i] = 100;
                }
            }
        }
        cost
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wall(map: &mut GridMap, x: f64, y: std::ops::Range<i32>) {
        for i in y {
            let p = [x, i as f64 * CELL];
            map.add_ray(p, p, true);
        }
    }

    #[test]
    fn plans_around_a_wall_with_clearance() {
        let mut map = GridMap::around([0.0, 0.0]);
        wall(&mut map, 2.0, -20..20);
        let path = map.plan([0.0, 0.0], [4.0, 0.0], 0.3).unwrap();
        assert!(path.iter().any(|p| p[1].abs() > 2.2));
        for p in &path {
            for w in map.occupied() {
                assert!((p[0] - w[0]).hypot(p[1] - w[1]) > 0.28);
            }
        }
    }

    #[test]
    fn says_so_when_there_is_no_way() {
        let mut map = GridMap::around([0.0, 0.0]);
        wall(&mut map, 2.0, -400..400);
        assert!(map.plan([0.0, 0.0], [4.0, 0.0], 0.3).is_none());
        assert!(map.plan([0.0, 0.0], [400.0, 0.0], 0.3).is_none());
    }

    #[test]
    fn forgets_obstacles_that_moved_away() {
        let mut map = GridMap::around([0.0, 0.0]);
        for _ in 0..20 {
            map.add_ray([0.0, 0.0], [2.0, 0.0], true);
        }
        assert_eq!(map.occupied().count(), 1);
        for _ in 0..20 {
            map.add_ray([0.0, 0.0], [5.0, 0.0], false);
        }
        assert_eq!(map.occupied().count(), 0);
    }
}
