//! A map that the robot draws itself from laser scans, and A* on top of it.

use nalgebra::{Matrix2, SymmetricEigen, Vector2};
use robo_msgs::Planner;
use std::cell::RefCell;
use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};
use std::ops::Range;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, PoisonError};

pub const CELL: f64 = 0.1;
/// Cells per side, at least: a map covers 80 m x 80 m around the starting
/// point. Maps of larger scenes have more, up to `MOST_CELLS`.
pub(crate) const N: usize = 800;
/// The most cells per side: 200 m x 200 m. Such a map takes 4 MB, and
/// planning on it some 40 MB more. Cells stay 0.1 m: coarser cells for
/// larger maps would need the stamps, rings and planners to follow.
pub const MOST_CELLS: usize = 2000;
/// Room kept around an area or a known map that a map is made to cover, in
/// metres.
pub(crate) const MARGIN: f64 = 2.0;

const HIT: i8 = 30;
const MISS: i8 = -10;
pub(crate) const LIMIT: i8 = 100;
pub(crate) const OCCUPIED: i8 = 25;
/// Extra distance to walls that paths prefer, beyond the robot's radius.
const COMFORT: f64 = 0.3;
/// The same for things that move, such as people.
const MOVING_COMFORT: f64 = 1.2;
/// For how many scans something that moved is kept at that distance.
const MOVING_SCANS: u32 = 10;
/// Evidence of a cell that is certainly free.
const FREE: i8 = -90;

/// How much longer the current path may be than the best one.
pub(crate) const KEEP: f64 = 1.2;
/// The cost of a cell in an area to keep out of, for a robot that is in
/// there already and must leave.
const LEAVING: u8 = 40;
/// How many hits are enough to know exactly where a wall is.
pub(crate) const WALL_HITS: u32 = 30;

pub(crate) type Cell = (usize, usize);
/// A point on a wall, and its direction if it is flat, as `GridMap::surface`
/// gives them.
pub(crate) type Surface = (Vector2<f64>, Option<Vector2<f64>>);
/// What `GridMap::surface_kept` keeps for each wall cell.
pub(crate) type Surfaces = HashMap<Cell, Surface>;

/// Why `GridMap::plan` found no way.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoWay {
    /// The goal or the robot is off the map.
    Far,
    /// The goal is in a zone to keep out of.
    KeptOut,
    /// The goal is on ground too steep for the robot: steeper than its
    /// `max_slope`.
    TooSteep,
    /// The goal is in an obstacle or a zone to keep out of, or too close to
    /// one for the robot's size.
    TooClose,
    /// Every way is closed.
    Closed,
}

impl NoWay {
    /// For people, if more can be said than that there is no way.
    pub fn says(self) -> Option<&'static str> {
        match self {
            NoWay::Far => Some(
                "The goal is too far away: it is off the robot's map, which reaches only \
                 so far around where the robot began, or around the scene.",
            ),
            NoWay::KeptOut => Some("The goal is in a zone to keep out of."),
            NoWay::TooSteep => {
                Some("The goal is on ground too steep for the robot (steeper than its max_slope).")
            }
            NoWay::TooClose => Some(
                "The goal is too close to an obstacle or a zone to keep out of, for the \
                 robot's size.",
            ),
            NoWay::Closed => None,
        }
    }
}

/// What `plan` keeps of every cell: the lowest cost to reach it and the cell
/// it is reached from, `u32::MAX` for none. Kept from plan to plan, so that
/// the large arrays are not made anew every time; `touched` are the cells to
/// set back, and `open` the cells to visit next.
///
/// `cost_map` keeps here the stamps for each radius, in `rings`: for up to
/// `RINGS` of them, the last used first, so that several robots thinking on
/// one thread do not push each other's out. What walls cost each map keeps
/// itself. It fills `spare` with the costs, and `give_back` returns it.
#[derive(Default)]
struct Scratch {
    best: Vec<u32>,
    parent: Vec<u32>,
    touched: Vec<u32>,
    open: BinaryHeap<Reverse<(u32, u32, Cell)>>,
    rings: Vec<Rings>,
    spare: Vec<u8>,
}

/// How many radii `Scratch` keeps the stamps for: robots of several sizes
/// may think on one thread.
const RINGS: usize = 16;
/// How many radii a map keeps the costs of its walls for.
const KEPT: usize = 2;

/// What the walls of one version of a map cost, for one radius.
struct WallCosts {
    version: u64,
    /// The bits of the radius.
    radius: u64,
    cost: Vec<u8>,
}

/// What a wall costs the cells around it, as `ring` gives it.
type Stamp = Vec<(i32, i32, u8)>;

/// The stamps that `cost_map` uses for one radius.
struct Rings {
    radius: f64,
    /// For walls, by where the wall is in its cell, in thirds.
    walls: Vec<Stamp>,
    /// For people.
    people: Stamp,
}

impl Rings {
    fn new(radius: f64) -> Self {
        // A wall near the border of two cells is seen now in one and now in
        // the other. From the middle of those, a door would open and close.
        // So use where the wall really is, to a third of a cell.
        let third = |i: usize| (i as f64 - 1.0) * CELL / 3.0;
        Self {
            radius,
            walls: (0..9)
                .map(|i| ring(radius, COMFORT, 30.0, [third(i % 3), third(i / 3)]))
                .collect(),
            people: ring(radius, MOVING_COMFORT, 60.0, [0.0; 2]),
        }
    }
}

/// Versions of maps: every change to where walls are takes the next one, so
/// that two maps with the same version have the same walls.
static VERSIONS: AtomicU64 = AtomicU64::new(0);

/// What a map's walls cost, as `cost_map` worked them out, for up to `KEPT`
/// radii, the last used first. Each map keeps its own, so that many robots
/// do not push each other's out; a copy of a map starts without.
#[derive(Default)]
struct Kept(Mutex<Vec<WallCosts>>);

impl Clone for Kept {
    fn clone(&self) -> Self {
        Self::default()
    }
}

thread_local! {
    static SCRATCH: RefCell<Scratch> = RefCell::default();
}

/// What a plan is asked for: see `GridMap::plan`.
pub(crate) struct Way<'a> {
    pub from: [f64; 2],
    pub to: [f64; 2],
    /// The least distance to walls.
    pub radius: f64,
    /// The path it is on.
    pub current: &'a [[f64; 2]],
    pub keep_out: &'a [[f64; 4]],
    /// Ground too steep for the robot, kept out of as `keep_out` is.
    pub steep: &'a [[f64; 4]],
    /// Other robots: x and y of each, and how far around that it takes
    /// room. See `Brain::set_others`.
    pub others: &'a [[f64; 3]],
}

#[derive(Clone)]
pub struct GridMap {
    pub(crate) origin: [f64; 2],
    /// Cells per side: the map is square, `side` x `side` cells.
    pub(crate) side: usize,
    /// Evidence per cell, row by row: above `OCCUPIED` is a wall, 0 is
    /// unknown.
    pub(crate) cells: Vec<i8>,
    /// The rows that walls were ever seen in, to skip the rest of the map.
    pub(crate) rows: Range<usize>,
    scans: u32,
    step: f64,
    /// Cells where something appeared in free space, and in which scan.
    moving: Vec<(Cell, u32)>,
    /// The average of the first laser hits in a cell, and how many there were.
    /// Much finer than the cells. It stops changing, so the map cannot drift.
    /// Cells with negative evidence are never in here. Looking something up is
    /// slow, so check `cells` first.
    pub(crate) walls: HashMap<Cell, (Vector2<f64>, u32)>,
    /// Changes with every change to the walls that `cost_map` counts.
    version: u64,
    /// The same, and also whenever a wall moves within its cell.
    fine: u64,
    kept: Kept,
}

impl GridMap {
    /// An empty map of 80 m x 80 m around `center`.
    pub fn around(center: [f64; 2]) -> Self {
        Self::square(center, N)
    }

    /// An empty map around `center` that also covers `area`, as
    /// `Brain::set_area` gives it: x and y of its middle, its length along x
    /// and its width along y. As `around` when that covers it already, and
    /// otherwise larger, around both, up to `MOST_CELLS` cells a side.
    pub fn covering(center: [f64; 2], area: [f64; 4]) -> Self {
        let [x, y, l, w] = area;
        if !area.iter().all(|v| v.is_finite()) {
            return Self::around(center);
        }
        let (low, high) = ([x - l / 2.0, y - w / 2.0], [x + l / 2.0, y + w / 2.0]);
        let low = [0, 1].map(|i| low[i].min(center[i]));
        let high = [0, 1].map(|i| high[i].max(center[i]));
        let half = N as f64 * CELL / 2.0 - MARGIN;
        let inside = |i: usize| low[i] >= center[i] - half && high[i] <= center[i] + half;
        if inside(0) && inside(1) {
            return Self::around(center);
        }
        let span = (high[0] - low[0]).max(high[1] - low[1]) + 2.0 * MARGIN;
        let middle = [(low[0] + high[0]) / 2.0, (low[1] + high[1]) / 2.0];
        Self::square(middle, Self::side_for(span))
    }

    /// How many cells a side of a map takes that is `span` metres wide: at
    /// least `N`, and at most `MOST_CELLS`.
    pub(crate) fn side_for(span: f64) -> usize {
        let cells = (span.max(0.0) / CELL).ceil();
        (cells.min(MOST_CELLS as f64) as usize).clamp(N, MOST_CELLS)
    }

    /// An empty map of `side` x `side` cells around `center`.
    pub(crate) fn square(center: [f64; 2], side: usize) -> Self {
        let half = side as f64 * CELL / 2.0;
        Self {
            origin: [center[0] - half, center[1] - half],
            side,
            cells: vec![0; side * side],
            rows: 0..0,
            scans: 0,
            step: 0.02,
            moving: Vec::new(),
            walls: HashMap::new(),
            version: VERSIONS.fetch_add(1, Ordering::Relaxed),
            fine: VERSIONS.fetch_add(1, Ordering::Relaxed),
            kept: Kept::default(),
        }
    }

    /// How long each side of the map is, in metres: it is square.
    pub fn reach(&self) -> f64 {
        self.side as f64 * CELL
    }

    /// Call this after walls changed, or where they are in their cells.
    pub(crate) fn changed(&mut self) {
        self.version = VERSIONS.fetch_add(1, Ordering::Relaxed);
        self.fine = self.version;
    }

    /// Like `version`, and it also changes whenever a wall moves within its
    /// cell: two maps with the same one have the same walls, to the
    /// millimetre.
    pub(crate) fn fine(&self) -> u64 {
        self.fine
    }

    /// Changes whenever the walls do, and no two maps share one: two maps
    /// with the same version have the same `occupied` cells.
    pub fn version(&self) -> u64 {
        self.version
    }

    /// Call this before adding the rays of a scan. `step` is the angle between
    /// two rays.
    pub fn begin_scan(&mut self, step: f64) {
        self.step = step;
        self.scans += 1;
        let now = self.scans;
        self.moving.retain(|(_, seen)| now - seen < MOVING_SCANS);
    }

    /// Call this instead of `begin_scan` before adding the rays of another
    /// scanner's scan of the same time, so that what moved is kept as long
    /// as with one scanner.
    pub fn same_turn(&mut self, step: f64) {
        self.step = step;
    }

    pub fn cell(&self, p: [f64; 2]) -> Option<Cell> {
        let x = (p[0] - self.origin[0]) / CELL;
        let y = (p[1] - self.origin[1]) / CELL;
        let ok = |v: f64| v >= 0.0 && v < self.side as f64;
        (ok(x) && ok(y)).then_some((x as usize, y as usize))
    }

    /// Whether the map has seen `p` free many times.
    pub(crate) fn is_free(&self, p: [f64; 2]) -> bool {
        self.cell(p)
            .is_some_and(|(x, y)| self.cells[y * self.side + x] <= FREE)
    }

    pub(crate) fn center(&self, (x, y): Cell) -> [f64; 2] {
        [
            self.origin[0] + (x as f64 + 0.5) * CELL,
            self.origin[1] + (y as f64 + 0.5) * CELL,
        ]
    }

    fn add(&mut self, (x, y): Cell, delta: i8) {
        let c = &mut self.cells[y * self.side + x];
        let before = *c;
        *c = c.saturating_add(delta).clamp(-LIMIT, LIMIT);
        let after = *c;
        if before >= 0 && after < 0 {
            self.walls.remove(&(x, y));
        }
        if (before >= OCCUPIED) != (after >= OCCUPIED) {
            self.changed();
        }
    }

    /// Adds one laser ray: free space up to `to`, and a wall there if it hit.
    /// A ray with no end, or no start, says nothing.
    pub fn add_ray(&mut self, from: [f64; 2], to: [f64; 2], hit: bool) {
        if !from.iter().chain(&to).all(|v| v.is_finite()) {
            return;
        }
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
                // A wall may be in another part of the cell. Only a ray that
                // would have hit it shows that it is gone.
                let free = self.cells[c.1 * self.side + c.0] < 0;
                let gone = free
                    || self.walls.get(&c).is_none_or(|(wall, _)| {
                        let to_wall = wall - Vector2::from(from);
                        let way = to_wall.norm();
                        let beside = Vector2::new(dx, dy).perp(&to_wall).abs() / dx.hypot(dy);
                        beside < 0.01 + 0.6 * self.step * way
                    });
                if gone {
                    self.add(c, MISS);
                }
            }
            last = c;
        }
        if let (true, Some(c)) = (hit, end) {
            let before = self.cells[c.1 * self.side + c.0];
            let part = self.part(c);
            if before <= FREE {
                self.moving.push((c, self.scans));
            }
            let (mean, hits) = self.walls.entry(c).or_insert((Vector2::zeros(), 0));
            if *hits < WALL_HITS {
                *hits += 1;
                *mean += (Vector2::from(to) - *mean) / f64::from(*hits);
                self.fine = VERSIONS.fetch_add(1, Ordering::Relaxed);
            }
            self.add(c, HIT);
            // Whatever is there now counts at once.
            let cell = &mut self.cells[c.1 * self.side + c.0];
            *cell = (*cell).max(OCCUPIED);
            self.use_row(c.1);
            // It is a wall now: one more, or one that may have moved to
            // another third of its cell.
            if before < OCCUPIED || self.part(c) != part {
                self.changed();
            }
        }
    }

    /// The closest known wall: a point on it, and its direction if it is flat.
    pub fn surface(&self, p: Vector2<f64>) -> Option<(Vector2<f64>, Option<Vector2<f64>>)> {
        let (cell, wall) = self.nearest_wall(p)?;
        Some(self.surface_at(cell, wall))
    }

    /// The same as `surface`, with what was worked out for each wall cell
    /// kept in `kept`, for a map that does not change in between.
    pub(crate) fn surface_kept(&self, p: Vector2<f64>, kept: &mut Surfaces) -> Option<Surface> {
        let (cell, wall) = self.nearest_wall(p)?;
        let found = kept
            .entry(cell)
            .or_insert_with(|| self.surface_at(cell, wall));
        Some(*found)
    }

    /// The cells around `cell`, two to each side.
    fn cells_near(&self, (x, y): Cell) -> impl Iterator<Item = Cell> {
        let n = self.side;
        let side = move |v: usize| v.saturating_sub(2)..(v + 3).min(n);
        side(x).flat_map(move |x| side(y).map(move |y| (x, y)))
    }

    /// A cell whose wall is known well, and where in it the wall is.
    fn known(&self, c: Cell) -> Option<(Cell, Vector2<f64>)> {
        if self.cells[c.1 * self.side + c.0] < OCCUPIED {
            return None;
        }
        let (mean, hits) = self.walls.get(&c)?;
        (*hits >= 2).then_some((c, *mean))
    }

    /// The known wall nearest to `p`: its cell, and where in it the wall is.
    pub(crate) fn nearest_wall(&self, p: Vector2<f64>) -> Option<(Cell, Vector2<f64>)> {
        self.cells_near(self.cell(p.into())?)
            .filter_map(|c| self.known(c))
            .min_by(|a, b| (a.1 - p).norm().total_cmp(&(b.1 - p).norm()))
    }

    /// `surface` for the wall at `wall` in `cell`.
    fn surface_at(&self, cell: Cell, wall: Vector2<f64>) -> Surface {
        let near: Vec<_> = (self.cells_near(cell))
            .filter_map(|c| self.known(c))
            .map(|(_, m)| m)
            .collect();
        if near.len() < 3 {
            return (wall, None);
        }
        let centre = near.iter().sum::<Vector2<f64>>() / near.len() as f64;
        let spread: Matrix2<f64> = (near.iter())
            .map(|m| (m - centre) * (m - centre).transpose())
            .sum();
        let eigen = SymmetricEigen::new(spread);
        let (thin, wide) = if eigen.eigenvalues[0] < eigen.eigenvalues[1] {
            (0, 1)
        } else {
            (1, 0)
        };
        let flat = eigen.eigenvalues[thin] < 0.1 * eigen.eigenvalues[wide];
        if flat {
            (centre, Some(eigen.eigenvectors.column(thin).into()))
        } else {
            (wall, None)
        }
    }

    /// Marks a place as occupied for good.
    pub fn block(&mut self, p: [f64; 2]) {
        if let Some((x, y)) = self.cell(p) {
            self.cells[y * self.side + x] = LIMIT;
            self.use_row(y);
            self.changed();
        }
    }

    pub(crate) fn use_row(&mut self, y: usize) {
        let rows = if self.rows.is_empty() {
            y..y + 1
        } else {
            self.rows.start.min(y)..self.rows.end.max(y + 1)
        };
        if rows != self.rows {
            self.rows = rows;
            self.changed();
        }
    }

    pub(crate) fn occupied_cells(&self) -> impl Iterator<Item = Cell> + '_ {
        let n = self.side;
        self.rows.clone().flat_map(move |y| {
            let row = self.cells[y * n..][..n].iter().enumerate();
            row.filter(|(_, c)| **c >= OCCUPIED)
                .map(move |(x, _)| (x, y))
        })
    }

    pub fn occupied(&self) -> impl Iterator<Item = [f64; 2]> + '_ {
        self.occupied_cells().map(|c| self.center(c))
    }

    /// Finds a path that keeps `radius` away from every known wall, and out of
    /// the areas in `keep_out`: x and y of the centre, the length along x, and
    /// the width along y. Unknown space counts as free: the robot looks while
    /// it drives and plans again.
    ///
    /// Keeps to `current`, the path it is on, unless that is blocked or another
    /// one is clearly better. Otherwise it could change its mind in front of an
    /// obstacle again and again.
    pub fn plan(
        &self,
        from: [f64; 2],
        to: [f64; 2],
        radius: f64,
        current: &[[f64; 2]],
        keep_out: &[[f64; 4]],
    ) -> Result<Vec<[f64; 2]>, NoWay> {
        let way = Way {
            from,
            to,
            radius,
            current,
            keep_out,
            steep: &[],
            others: &[],
        };
        self.search(&way, Planner::AStar, None)
    }

    /// The cells of the robot and of the goal, and what every cell costs, or
    /// why there is no way.
    pub(crate) fn costs(&self, way: &Way) -> Result<(Cell, Cell, Vec<u8>), NoWay> {
        let (from, to) = (way.from, way.to);
        let (Some(start), Some(goal)) = (self.cell(from), self.cell(to)) else {
            return Err(NoWay::Far);
        };
        let inside =
            |[x, y, l, w]: [f64; 4]| (to[0] - x).abs() <= l / 2.0 && (to[1] - y).abs() <= w / 2.0;
        if way.keep_out.iter().any(|a| inside(*a)) {
            return Err(NoWay::KeptOut);
        }
        if way.steep.iter().any(|a| inside(*a)) {
            return Err(NoWay::TooSteep);
        }
        let cost = self.cost_map(way, start);
        if cost[goal.1 * self.side + goal.0] == u8::MAX {
            give_back(cost);
            return Err(NoWay::TooClose);
        }
        Ok((start, goal, cost))
    }

    /// `plan` from cell to cell: A*, Dijkstra, which searches evenly in
    /// every direction, or Theta*, which goes straight from a cell's parent
    /// wherever nothing is in between. Others search as A* does. `seen` gets
    /// the cells that it expanded, in their order.
    pub(crate) fn search(
        &self,
        way: &Way,
        how: Planner,
        mut seen: Option<&mut Vec<[f64; 2]>>,
    ) -> Result<Vec<[f64; 2]>, NoWay> {
        let (start, goal, cost) = self.costs(way)?;
        let (from, to, current) = (way.from, way.to, way.current);
        let even = how == Planner::Dijkstra;
        let any_angle = how == Planner::ThetaStar;
        let h = |(x, y): Cell| {
            if even {
                return 0;
            }
            let (dx, dy) = (x.abs_diff(goal.0) as u32, y.abs_diff(goal.1) as u32);
            10 * dx.max(dy) + 4 * dx.min(dy)
        };
        let n = self.side;
        let found = SCRATCH.with_borrow_mut(|scratch| {
            let Scratch {
                best,
                parent,
                touched,
                open,
                ..
            } = scratch;
            // Only the cells that the last plan reached are set back.
            for &i in touched.iter() {
                best[i as usize] = u32::MAX;
                parent[i as usize] = u32::MAX;
            }
            touched.clear();
            best.resize(n * n, u32::MAX);
            parent.resize(n * n, u32::MAX);
            open.clear();
            let first = start.1 * n + start.0;
            best[first] = 0;
            touched.push(first as u32);
            open.push(Reverse((h(start), 0u32, start)));
            while let Some(Reverse((_, g, c))) = open.pop() {
                let i = c.1 * n + c.0;
                if g > best[i] {
                    continue;
                }
                if let Some(seen) = seen.as_mut() {
                    seen.push(self.center(c));
                }
                if c == goal {
                    if self
                        .length(current, from, to, &cost)
                        .is_some_and(|l| f64::from(l) < KEEP * f64::from(g))
                    {
                        return Ok(current.to_vec());
                    }
                    let mut path = vec![to];
                    let mut at = parent[i];
                    while at != u32::MAX {
                        path.push(self.center((at as usize % n, at as usize / n)));
                        at = parent[at as usize];
                    }
                    path.reverse();
                    if any_angle {
                        // Its straight lines, with a point in every cell.
                        path = densify(&path);
                    }
                    return Ok(path);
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
                    if x < 0 || y < 0 || x >= n as i32 || y >= n as i32 {
                        continue;
                    }
                    let j = y as usize * n + x as usize;
                    if cost[j] == u8::MAX {
                        continue;
                    }
                    let next = (x as usize, y as usize);
                    let mut g = g + len + cost[j] as u32;
                    let mut via = i as u32;
                    if any_angle && parent[i] != u32::MAX {
                        // Straight from the parent, if nothing is in between.
                        let p = parent[i] as usize;
                        if let Some(straight) = self.sight(&cost, (p % n, p / n), next)
                            && best[p] + straight <= g
                        {
                            (g, via) = (best[p] + straight, p as u32);
                        }
                    }
                    if g < best[j] {
                        if best[j] == u32::MAX {
                            touched.push(j as u32);
                        }
                        best[j] = g;
                        parent[j] = via;
                        open.push(Reverse((g + h(next), g, next)));
                    }
                }
            }
            Err(NoWay::Closed)
        });
        give_back(cost);
        found
    }

    /// What the straight way from cell `a` to cell `b` costs, in the units
    /// of `plan`, or None if it passes a cell where the robot does not fit.
    fn sight(&self, cost: &[u8], a: Cell, b: Cell) -> Option<u32> {
        let (dx, dy) = (b.0 as f64 - a.0 as f64, b.1 as f64 - a.1 as f64);
        let cells = dx.hypot(dy);
        // Three looks per cell, so that no corner is cut.
        let steps = (3.0 * cells).ceil().max(1.0) as usize;
        let mut sum = (10.0 * cells).round() as u32;
        let mut last = a;
        for k in 1..=steps {
            let f = k as f64 / steps as f64;
            let x = (a.0 as f64 + 0.5 + f * dx) as usize;
            let y = (a.1 as f64 + 0.5 + f * dy) as usize;
            if (x, y) == last {
                continue;
            }
            let c = cost[y * self.side + x];
            if c == u8::MAX {
                return None;
            }
            sum += u32::from(c);
            last = (x, y);
        }
        Some(sum)
    }

    /// How long a path is, in the units of `plan`. None if it is not usable.
    pub(crate) fn length(
        &self,
        path: &[[f64; 2]],
        from: [f64; 2],
        to: [f64; 2],
        cost: &[u8],
    ) -> Option<u32> {
        let apart = |a: &[f64; 2], b: &[f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
        if apart(path.first()?, &from) > 0.3 || apart(path.last()?, &to) > CELL {
            return None;
        }
        let mut sum = 0;
        for pair in path.windows(2) {
            let (x, y) = self.cell(pair[1])?;
            let c = cost[y * self.side + x];
            if c == u8::MAX {
                return None;
            }
            sum += (10.0 * apart(&pair[0], &pair[1]) / CELL).round() as u32 + u32::from(c);
        }
        Some(sum)
    }

    /// The cells that an area touches: x and y of its centre, its length along
    /// x, and its width along y.
    fn area(&self, [x, y, l, w]: [f64; 4]) -> impl Iterator<Item = Cell> {
        let last = self.side as f64 - 1.0;
        let span = |middle: f64, size: f64, origin: f64| {
            let low = ((middle - size / 2.0 - origin) / CELL).floor().max(0.0);
            let high = ((middle + size / 2.0 - origin) / CELL).floor();
            let high = high.min(last);
            // Empty when the area is off the map.
            low as usize..(high + 1.0).max(low) as usize
        };
        let xs = span(x, l, self.origin[0]);
        let ys = span(y, w, self.origin[1]);
        ys.flat_map(move |y| xs.clone().map(move |x| (x, y)))
    }

    /// 255 is forbidden; lower values make cells close to walls less attractive.
    ///
    /// Every stamp takes the larger cost wherever it overlaps another, so
    /// their order does not matter: what walls cost is kept from plan to plan
    /// while the map's walls and the radius stay the same.
    fn cost_map(&self, way: &Way, start: Cell) -> Vec<u8> {
        let (radius, keep_out, steep) = (way.radius, way.keep_out, way.steep);
        let bits = radius.to_bits();
        let n = self.side;
        let mut walls = self.kept.0.lock().unwrap_or_else(PoisonError::into_inner);
        let mut cost = SCRATCH.with_borrow_mut(|scratch| {
            let Scratch { rings, spare, .. } = scratch;
            // The last used comes first.
            match rings.iter().position(|r| r.radius.to_bits() == bits) {
                Some(i) => rings[..=i].rotate_right(1),
                None => {
                    rings.truncate(RINGS - 1);
                    rings.insert(0, Rings::new(radius));
                }
            }
            let rings = &rings[0];
            let of = (self.version, bits);
            match walls.iter().position(|w| (w.version, w.radius) == of) {
                Some(i) => walls[..=i].rotate_right(1),
                None => {
                    // What the walls cost before they changed, or the costs
                    // used longest ago, make room.
                    let old = (walls.iter())
                        .position(|w| w.radius == bits)
                        .or_else(|| (walls.len() >= KEPT).then_some(KEPT - 1));
                    let mut kept = old.map(|i| walls.remove(i).cost).unwrap_or_default();
                    kept.clear();
                    kept.resize(n * n, 0);
                    for cell in self.occupied_cells() {
                        apply(&mut kept, n, cell, &rings.walls[self.part(cell)]);
                    }
                    let costs = WallCosts {
                        version: self.version,
                        radius: bits,
                        cost: kept,
                    };
                    walls.insert(0, costs);
                }
            }
            let mut cost = std::mem::take(spare);
            cost.clear();
            cost.extend_from_slice(&walls[0].cost);
            self.add_people(&mut cost, &rings.people);
            // Areas to keep out of are walls, unless the robot is in one
            // already: then it may cross it on its way out, though not for
            // free.
            for &area in keep_out.iter().chain(steep) {
                let leaving = self.area(area).any(|c| c == start);
                for cell in self.area(area) {
                    if leaving {
                        apply(&mut cost, n, cell, &[(0, 0, LEAVING)]);
                    } else {
                        apply(&mut cost, n, cell, &rings.walls[4]);
                    }
                }
            }
            cost
        });
        drop(walls);
        // Other robots: never closer than both together, and kept as far
        // away as people beyond that. A robot that is already closer may
        // still go anywhere, though away is cheaper, or neither could move.
        for &[x, y, room] in way.others {
            let Some(c) = self.cell([x, y]) else {
                continue;
            };
            let middle = self.center(c);
            let at = [x - middle[0], y - middle[1]];
            let apart = radius + room;
            let stamp = if (way.from[0] - x).hypot(way.from[1] - y) > apart {
                ring(apart, MOVING_COMFORT, 60.0, at)
            } else {
                ring(0.0, apart + MOVING_COMFORT, 120.0, at)
            };
            apply(&mut cost, n, c, &stamp);
        }
        // A robot that is already too close to a wall must be able to leave.
        let r = (radius / CELL).ceil() as i32;
        for y in (start.1 as i32 - r).max(0)..(start.1 as i32 + r + 1).min(n as i32) {
            for x in (start.0 as i32 - r).max(0)..(start.0 as i32 + r + 1).min(n as i32) {
                let i = y as usize * n + x as usize;
                if cost[i] == u8::MAX && self.cells[i] < OCCUPIED {
                    cost[i] = 100;
                }
            }
        }
        cost
    }

    /// Where in its cell the wall in `cell` is, in thirds along x and y, as
    /// `Rings::walls` counts them: the middle, 4, if that is not known.
    fn part(&self, cell: Cell) -> usize {
        self.walls.get(&cell).map_or(4, |(mean, _)| {
            let middle = self.center(cell);
            let third = |i: usize| ((mean[i] - middle[i]) / CELL * 3.0 + 1.5) as usize;
            third(0).min(2) + 3 * third(1).min(2)
        })
    }

    /// Keeps paths farther from people: cells where something appeared in
    /// free space, with others near, get `people` around them.
    fn add_people(&self, cost: &mut [u8], people: &[(i32, i32, u8)]) {
        // The edge of a wall can also come and go, but only as one or two
        // cells. People are wider. Each cell counts once.
        let mut cells: Vec<Cell> = self.moving.iter().map(|(c, _)| *c).collect();
        cells.sort_unstable();
        cells.dedup();
        for &c in &cells {
            if self.cells[c.1 * self.side + c.0] < OCCUPIED {
                continue;
            }
            // Those within three cells: their x is within three, and they
            // are sorted by x first.
            let first = cells.partition_point(|o| o.0 + 3 < c.0);
            let group = (cells[first..].iter())
                .take_while(|o| o.0 <= c.0 + 3)
                .filter(|o| o.1.abs_diff(c.1) <= 3)
                .count();
            if group >= 3 {
                apply(cost, self.side, c, people);
            }
        }
    }
}

/// Returns what `cost_map` gave, to be filled again next time.
pub(crate) fn give_back(cost: Vec<u8>) {
    SCRATCH.with_borrow_mut(|scratch| scratch.spare = cost);
}

/// Raises the cells around `cell` to what `stamp` says they cost, where it
/// says more, on a map of `n` cells a side.
fn apply(cost: &mut [u8], n: usize, (cx, cy): Cell, stamp: &[(i32, i32, u8)]) {
    for &(dx, dy, v) in stamp {
        let (x, y) = (cx as i32 + dx, cy as i32 + dy);
        if x >= 0 && y >= 0 && x < n as i32 && y < n as i32 {
            let c = &mut cost[y as usize * n + x as usize];
            *c = (*c).max(v);
        }
    }
}

/// What a wall costs the cells around it, from its cell: those within
/// `radius` are forbidden (255), and those up to `comfort` farther less
/// attractive, up to `top`. `at` is where the wall is within its cell.
fn ring(radius: f64, comfort: f64, top: f64, at: [f64; 2]) -> Stamp {
    let reach = ((radius + comfort) / CELL).ceil() as i32;
    let mut stamp = Vec::new();
    for dy in -reach..=reach {
        for dx in -reach..=reach {
            let d = (f64::from(dx) * CELL - at[0]).hypot(f64::from(dy) * CELL - at[1]);
            if d <= radius {
                stamp.push((dx, dy, u8::MAX));
            } else if d < radius + comfort {
                let v = top * (1.0 - (d - radius) / comfort);
                stamp.push((dx, dy, v as u8));
            }
        }
    }
    stamp
}

/// The same way, with a point at least in every cell, as the driving
/// expects.
pub(crate) fn densify(path: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut out = Vec::new();
    for pair in path.windows(2) {
        let [a, b] = [pair[0], pair[1]];
        let steps = ((b[0] - a[0]).hypot(b[1] - a[1]) / CELL).ceil().max(1.0) as usize;
        for k in 0..steps {
            let f = k as f64 / steps as f64;
            out.push([a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])]);
        }
    }
    out.extend(path.last());
    out
}

impl GridMap {
    /// The parts of uneven ground that are too steep to drive or walk on, as
    /// `Brain::set_keep_out` takes areas: x and y of the middle, the length
    /// along x and the width along y. The ground is a grid of `heights`, in
    /// metres, `counts[0]` along x and `counts[1]` along y, row by row from
    /// the lowest y, each row from the lowest x. It reaches `size` metres
    /// around `middle`. A cell between four heights is too steep where it
    /// slopes more than `limit` degrees. Neighbouring cells make one area.
    pub fn steep_areas(
        middle: [f64; 2],
        size: [f64; 2],
        counts: [usize; 2],
        heights: &[f64],
        limit: f64,
    ) -> Vec<[f64; 4]> {
        let [nx, ny] = counts;
        if nx < 2 || ny < 2 || heights.len() != nx * ny {
            return Vec::new();
        }
        let [dx, dy] = [size[0] / (nx - 1) as f64, size[1] / (ny - 1) as f64];
        let most = limit.to_radians().tan();
        let h = |i: usize, j: usize| heights[j * nx + i];
        let steep = |i: usize, j: usize| {
            let along = (h(i + 1, j) - h(i, j) + h(i + 1, j + 1) - h(i, j + 1)) / (2.0 * dx);
            let across = (h(i, j + 1) - h(i, j) + h(i + 1, j + 1) - h(i + 1, j)) / (2.0 * dy);
            along.hypot(across) > most
        };
        // Runs of steep cells along each row, and runs of the same cells on
        // top of each other: first and last cell along x -> first and last
        // row.
        let mut open: Vec<([usize; 2], [usize; 2])> = Vec::new();
        let mut done = Vec::new();
        for j in 0..ny - 1 {
            let mut runs: Vec<[usize; 2]> = Vec::new();
            for i in (0..nx - 1).filter(|&i| steep(i, j)) {
                match runs.last_mut() {
                    Some(run) if run[1] + 1 == i => run[1] = i,
                    _ => runs.push([i, i]),
                }
            }
            let (kept, ended): (Vec<_>, Vec<_>) = std::mem::take(&mut open)
                .into_iter()
                .partition(|(run, rows)| rows[1] + 1 == j && runs.contains(run));
            done.extend(ended);
            open = kept;
            for run in runs {
                match open.iter_mut().find(|(r, _)| *r == run) {
                    Some((_, rows)) => rows[1] = j,
                    None => open.push((run, [j, j])),
                }
            }
        }
        done.extend(open);
        let low = [middle[0] - size[0] / 2.0, middle[1] - size[1] / 2.0];
        let area = |([i0, i1], [j0, j1]): ([usize; 2], [usize; 2])| {
            let (l, w) = ((i1 - i0 + 1) as f64 * dx, (j1 - j0 + 1) as f64 * dy);
            [
                low[0] + i0 as f64 * dx + l / 2.0,
                low[1] + j0 as f64 * dy + w / 2.0,
                l,
                w,
            ]
        };
        done.into_iter().map(area).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A slope of 30° in the middle of flat ground is kept out of, as one
    /// area; a slope of 10° is not.
    #[test]
    fn steep_ground_is_kept_out_of() {
        // 5 heights along x and 3 along y, 1 m apart: x from -2 to 2.
        let ramp = |degrees: f64| {
            let rise = degrees.to_radians().tan();
            let row = [0.0, 0.0, rise, rise, rise];
            row.repeat(3)
        };
        let areas =
            |degrees| GridMap::steep_areas([0.0; 2], [4.0, 2.0], [5, 3], &ramp(degrees), 20.0);
        assert!(areas(10.0).is_empty());
        let steep = areas(30.0);
        assert_eq!(steep, vec![[-0.5, 0.0, 1.0, 2.0]]);
    }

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
        let path = map.plan([0.0, 0.0], [4.0, 0.0], 0.3, &[], &[]).unwrap();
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
        let plan = |to| map.plan([0.0, 0.0], to, 0.3, &[], &[]).err();
        assert_eq!(plan([4.0, 0.0]), Some(NoWay::Closed));
        assert_eq!(plan([400.0, 0.0]), Some(NoWay::Far));
        // On the wall itself.
        assert_eq!(plan([2.0, 0.0]), Some(NoWay::TooClose));
    }

    #[test]
    fn keeps_out_of_areas_and_says_so_for_a_goal_in_one() {
        let map = GridMap::around([0.0, 0.0]);
        let zone = [[0.0, 0.0, 2.0, 2.0]];
        let path = map.plan([-4.0, 0.0], [4.0, 0.0], 0.3, &[], &zone).unwrap();
        // Around it, with room for the robot.
        assert!(path.iter().all(|p| p[0].abs() > 1.2 || p[1].abs() > 1.2));
        let into = map.plan([-4.0, 0.0], [0.5, 0.0], 0.3, &[], &zone);
        assert_eq!(into.err(), Some(NoWay::KeptOut));
    }

    #[test]
    fn keeps_off_steep_ground_and_says_which_it_is() {
        let map = GridMap::around([0.0, 0.0]);
        let zone = [[0.0, 2.0, 1.0, 1.0]];
        let steep = [[0.0, 0.0, 2.0, 2.0]];
        let way = |to: [f64; 2]| Way {
            from: [-4.0, 0.0],
            to,
            radius: 0.3,
            current: &[],
            keep_out: &zone,
            steep: &steep,
            others: &[],
        };
        let path = map.search(&way([4.0, 0.0]), Planner::AStar, None).unwrap();
        assert!(path.iter().all(|p| p[0].abs() > 1.2 || p[1].abs() > 1.2));
        let onto = map.search(&way([0.5, 0.0]), Planner::AStar, None);
        assert_eq!(onto.err(), Some(NoWay::TooSteep));
        let into = map.search(&way([0.0, 2.0]), Planner::AStar, None);
        assert_eq!(into.err(), Some(NoWay::KeptOut));
        assert_ne!(NoWay::TooSteep.says(), NoWay::KeptOut.says());
    }

    #[test]
    fn a_robot_inside_an_area_to_keep_out_of_can_leave_it() {
        let map = GridMap::around([0.0, 0.0]);
        let zone = [[0.0, 0.0, 4.0, 4.0]];
        let path = map.plan([0.0, 0.0], [5.0, 0.0], 0.3, &[], &zone).unwrap();
        assert!(path.iter().any(|p| p[0] > 2.5));
    }

    #[test]
    fn keeps_clear_of_other_robots() {
        let map = GridMap::around([0.0, 0.0]);
        let others = [[2.0, 0.0, 0.4]];
        let way = |from: [f64; 2]| Way {
            from,
            to: [4.0, 0.0],
            radius: 0.3,
            current: &[],
            keep_out: &[],
            steep: &[],
            others: &others,
        };
        let path = map.search(&way([0.0, 0.0]), Planner::AStar, None).unwrap();
        let near = |p: &[f64; 2]| (p[0] - 2.0).hypot(p[1]);
        assert!(path.iter().all(|p| near(p) > 0.65));
        // Right beside it, it can still get away.
        let away = map.search(&way([2.5, 0.0]), Planner::AStar, None);
        assert!(away.is_ok(), "{away:?}");
    }

    #[test]
    fn remembers_a_doorpost_when_rays_pass_beside_it() {
        let mut map = GridMap::around([0.0, 0.0]);
        map.add_ray([0.0, 0.0], [2.0, 0.02], true);
        for _ in 0..50 {
            map.add_ray([0.0, 0.0], [4.0, 0.16], false);
        }
        assert_eq!(map.occupied().count(), 1);
    }

    #[test]
    fn the_kept_costs_of_walls_are_those_of_a_fresh_build() {
        let mut map = GridMap::around([0.0, 0.0]);
        let mut seed = 5u64;
        let mut random = move || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 33) as f64 / (1u64 << 31) as f64
        };
        let start = map.cell([0.0, 0.0]).unwrap();
        for round in 0..40 {
            // Walls in a ring around the robot, seen again and again, and
            // now and then missed.
            for _ in 0..30 {
                let (a, d) = (6.3 * random(), 2.0 + 0.4 * random());
                let hit = random() < 0.8;
                map.add_ray([0.0, 0.0], [d * a.cos(), d * a.sin()], hit);
            }
            if round % 7 == 0 {
                map.block([4.0 * random() - 2.0, 4.0 * random() - 2.0]);
            }
            let way = Way {
                from: [0.0, 0.0],
                to: [3.0, 0.0],
                radius: [0.3, 0.3, 0.2][round % 3],
                current: &[],
                keep_out: &[[1.0, 1.0, 0.4, 0.4]],
                steep: &[[-1.0, 1.0, 0.4, 0.4]],
                others: &[],
            };
            let kept = map.cost_map(&way, start);
            map.kept.0.lock().unwrap().clear();
            let fresh = map.cost_map(&way, start);
            assert!(kept == fresh, "round {round}");
        }
    }

    #[test]
    fn each_map_keeps_the_costs_of_its_own_walls() {
        let mut a = GridMap::around([0.0, 0.0]);
        let mut b = GridMap::around([0.0, 0.0]);
        wall(&mut a, 2.0, -5..5);
        wall(&mut b, -2.0, -5..5);
        let way = Way {
            from: [0.0, 0.0],
            to: [3.0, 3.0],
            radius: 0.3,
            current: &[],
            keep_out: &[],
            steep: &[],
            others: &[],
        };
        let start = a.cell([0.0, 0.0]).unwrap();
        let kept = |map: &GridMap| -> Vec<u64> {
            let walls = map.kept.0.lock().unwrap();
            walls.iter().map(|w| w.version).collect()
        };
        for _ in 0..3 {
            give_back(a.cost_map(&way, start));
            give_back(b.cost_map(&way, start));
            assert_eq!(kept(&a), [a.version()]);
            assert_eq!(kept(&b), [b.version()]);
        }
        // A map that changed keeps what its new walls cost in the place of
        // the old, and a copy starts without.
        a.block([1.0, 1.0]);
        give_back(a.cost_map(&way, start));
        assert_eq!(kept(&a), [a.version()]);
        assert!(kept(&a.clone()).is_empty());
    }

    #[test]
    fn a_map_covers_a_large_area_and_no_more_than_it_must() {
        // A small scene fits in the usual map.
        let small = GridMap::covering([1.0, 2.0], [0.0, 0.0, 20.0, 14.0]);
        assert_eq!(small.side, N);
        assert_eq!(
            small.cell([1.0, 2.0]),
            GridMap::around([1.0, 2.0]).cell([1.0, 2.0])
        );
        // A long one gets a larger map, which holds all of it.
        let long = GridMap::covering([-50.0, 0.0], [0.0, 0.0, 150.0, 20.0]);
        assert!(long.side > N && long.side <= MOST_CELLS);
        for p in [[-74.0, -9.0], [74.0, 9.0], [-50.0, 0.0]] {
            assert!(long.cell(p).is_some(), "{p:?}");
        }
        let way = long.plan([-70.0, 0.0], [70.0, 0.0], 0.3, &[], &[]);
        assert!(way.is_ok_and(|path| path.len() > 1000));
        // None is larger than the most.
        let huge = GridMap::covering([0.0, 0.0], [0.0, 0.0, 900.0, 900.0]);
        assert_eq!(huge.side, MOST_CELLS);
        assert_eq!(huge.reach(), MOST_CELLS as f64 * CELL);
    }

    #[test]
    fn rays_without_an_end_change_nothing() {
        let mut map = GridMap::around([0.0, 0.0]);
        let version = map.version();
        map.add_ray([0.0, 0.0], [f64::INFINITY, 0.0], true);
        map.add_ray([0.0, 0.0], [f64::NAN, 1.0], false);
        map.add_ray([f64::NEG_INFINITY, 0.0], [1.0, 0.0], true);
        assert_eq!(map.version(), version);
        assert_eq!(map.occupied().count(), 0);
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
