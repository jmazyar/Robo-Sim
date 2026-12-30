//! The ways to plan a path on the map that a robot can choose from. A*,
//! Dijkstra and Theta* search from cell to cell, as `GridMap::search` does.
//! RRT* grows a tree of random points in free space instead, and keeps
//! improving it: a new point joins the tree where its way back to the start is
//! cheapest, and points near it change over to it when that makes their way
//! cheaper.

use crate::Workings;
use crate::grid::{CELL, GridMap, KEEP, NoWay, Way, densify, give_back};
use robo_msgs::Planner;

/// The longest branch of the tree, in metres.
const BRANCH: f64 = 0.5;
/// Points of the tree this close to a new one may become its parent, or its
/// children, in metres.
const NEAR: f64 = 1.2;
/// How many random points the tree tries every time it plans.
const BUDGET: usize = 1500;
/// How often the random point is the goal itself.
const GOAL_BIAS: f64 = 0.1;
/// How far beyond the robot and the goal the tree looks for a way, in metres.
const ROOM: f64 = 4.0;
/// The side of the squares that `Buckets` sorts points into: a little more
/// than `NEAR`, so that rounding never hides a near point.
const BUCKET: f64 = 1.01 * NEAR;

/// Plans with the chosen method. `workings`, if given, gets what it tried.
pub(crate) fn plan(
    map: &GridMap,
    how: Planner,
    way: &Way,
    workings: Option<&mut Workings>,
) -> Result<Vec<[f64; 2]>, NoWay> {
    match (how, workings) {
        (Planner::RrtStar, w) => rrt_star(map, way, w.map(|w| &mut w.tree)),
        (_, Some(w)) => {
            w.expanded.clear();
            map.search(way, how, Some(&mut w.expanded))
        }
        (_, None) => map.search(way, how, None),
    }
}

/// A point of the tree: where it is, its parent, and what the way from the
/// parent costs.
struct Node {
    at: [f64; 2],
    parent: usize,
    step: f64,
}

fn apart(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// The points of the tree, sorted into squares of `BUCKET`, so that finding
/// the nearest ones looks at few. Each square lists its points in the order
/// that they were added.
struct Buckets {
    /// The corner of the first square.
    low: [f64; 2],
    /// Squares along x and y.
    size: [usize; 2],
    squares: Vec<Vec<usize>>,
}

impl Buckets {
    /// For points from `low` to `high`. Points outside go to the squares at
    /// the edge.
    fn new(low: [f64; 2], high: [f64; 2]) -> Self {
        let squares = |i: usize| ((high[i] - low[i]) / BUCKET).max(0.0) as usize + 1;
        let size = [squares(0), squares(1)];
        Self {
            low,
            size,
            squares: vec![Vec::new(); size[0] * size[1]],
        }
    }

    /// The square of `p`, along x and y.
    fn of(&self, p: [f64; 2]) -> [usize; 2] {
        let along = |i: usize| {
            let square = ((p[i] - self.low[i]) / BUCKET).max(0.0) as usize;
            square.min(self.size[i] - 1)
        };
        [along(0), along(1)]
    }

    /// Adds point `k`, which is at `p`.
    fn add(&mut self, k: usize, p: [f64; 2]) {
        let [x, y] = self.of(p);
        self.squares[y * self.size[0] + x].push(k);
    }

    /// The points of `nodes` within `NEAR` of `p`, in the order that they
    /// were added, into `out`.
    fn near(&self, nodes: &[Node], p: [f64; 2], out: &mut Vec<usize>) {
        out.clear();
        let [x, y] = self.of(p);
        for sy in y.saturating_sub(1)..(y + 2).min(self.size[1]) {
            for sx in x.saturating_sub(1)..(x + 2).min(self.size[0]) {
                let square = &self.squares[sy * self.size[0] + sx];
                let close = square.iter().filter(|&&k| apart(nodes[k].at, p) <= NEAR);
                out.extend(close);
            }
        }
        out.sort_unstable();
    }

    /// The point of `nodes` nearest to `p`, the first added of several as
    /// near, as a search through all of them finds it.
    fn nearest(&self, nodes: &[Node], p: [f64; 2]) -> usize {
        let [x, y] = self.of(p).map(|v| v as i64);
        let [w, h] = self.size.map(|v| v as i64);
        let mut best: Option<(f64, usize)> = None;
        // Ring after ring of squares around that of `p`. Points in ring `r`
        // are at least `r - 1` squares away.
        for r in 0..w.max(h) {
            if let Some((d, _)) = best
                && d < (r - 1) as f64 * BUCKET - 1e-6
            {
                break;
            }
            for sy in (y - r).max(0)..=(y + r).min(h - 1) {
                // Only the edge of the ring.
                let edge = sy == y - r || sy == y + r;
                let step = if edge { 1 } else { 2 * r as usize };
                for sx in (x - r..=x + r).step_by(step) {
                    if !(0..w).contains(&sx) {
                        continue;
                    }
                    for &k in &self.squares[(sy * w + sx) as usize] {
                        let d = apart(nodes[k].at, p);
                        if best.is_none_or(|(b, i)| d < b || (d == b && k < i)) {
                            best = Some((d, k));
                        }
                    }
                }
            }
        }
        best.map_or(0, |(_, k)| k)
    }
}

/// What the way from the start to node `k` costs.
fn cost_of(nodes: &[Node], mut k: usize) -> f64 {
    let mut sum = 0.0;
    // A tree has no loops, but a wrong one must not hang the robot.
    for _ in 0..nodes.len() {
        if k == 0 {
            break;
        }
        sum += nodes[k].step;
        k = nodes[k].parent;
    }
    sum
}

/// RRT*, with the same rules as `GridMap::plan`: the same distance to walls
/// and areas to keep out of, and it keeps to the current path unless the new
/// one is clearly better. The random numbers are the same every time.
fn rrt_star(
    map: &GridMap,
    way: &Way,
    tree: Option<&mut Vec<[[f64; 2]; 2]>>,
) -> Result<Vec<[f64; 2]>, NoWay> {
    let (_, _, cost) = map.costs(way)?;
    let planned = grow(map, way, tree, &cost);
    // The costs are large: the next plan uses them again.
    give_back(cost);
    planned
}

/// RRT* on what every cell `cost`s.
fn grow(
    map: &GridMap,
    way: &Way,
    mut tree: Option<&mut Vec<[[f64; 2]; 2]>>,
    cost: &[u8],
) -> Result<Vec<[f64; 2]>, NoWay> {
    if let Some(tree) = tree.as_mut() {
        tree.clear();
    }
    let (from, to) = (way.from, way.to);
    // What the straight way from a to b costs, in the units of `plan`, or
    // None if the robot does not fit somewhere on it.
    let line = |a: [f64; 2], b: [f64; 2]| -> Option<f64> {
        let length = apart(a, b);
        let steps = (2.0 * length / CELL).ceil().max(1.0) as usize;
        let mut extra = 0.0;
        for k in 1..=steps {
            let f = k as f64 / steps as f64;
            let (x, y) = map.cell([a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])])?;
            let c = cost[y * map.side + x];
            if c == u8::MAX {
                return None;
            }
            extra += f64::from(c);
        }
        Some(10.0 * length / CELL + extra / 2.0)
    };
    let keep = |path: Vec<[f64; 2]>| {
        let new = map.length(&path, from, to, cost);
        let old = map.length(way.current, from, to, cost);
        let stay = match (old, new) {
            (Some(old), Some(new)) => f64::from(old) < KEEP * f64::from(new),
            _ => false,
        };
        if stay { way.current.to_vec() } else { path }
    };
    if line(from, to).is_some() {
        return Ok(keep(densify(&[from, to])));
    }

    // Where the random points may fall: around the robot and the goal, on
    // the map.
    let edge = [0, 1].map(|i| map.origin[i] + CELL);
    let far = [0, 1].map(|i| map.origin[i] + (map.side - 1) as f64 * CELL);
    let low = [0, 1].map(|i| (from[i].min(to[i]) - ROOM).max(edge[i]));
    let high = [0, 1].map(|i| (from[i].max(to[i]) + ROOM).min(far[i]));
    let mut seed = 7u64;
    let mut random = || {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (seed >> 33) as f64 / (1u64 << 31) as f64
    };
    let mut nodes = vec![Node {
        at: from,
        parent: 0,
        step: 0.0,
    }];
    let mut buckets = Buckets::new(low, high);
    buckets.add(0, from);
    let mut near = Vec::new();
    for _ in 0..BUDGET {
        let target = if random() < GOAL_BIAS {
            to
        } else {
            let x = low[0] + (high[0] - low[0]) * random();
            [x, low[1] + (high[1] - low[1]) * random()]
        };
        let nearest = buckets.nearest(&nodes, target);
        let p = nodes[nearest].at;
        let d = apart(p, target);
        if d < 1e-9 {
            continue;
        }
        let s = (BRANCH / d).min(1.0);
        let new = [p[0] + s * (target[0] - p[0]), p[1] + s * (target[1] - p[1])];
        buckets.near(&nodes, new, &mut near);
        // The parent that makes the way from the start cheapest.
        let mut best: Option<(usize, f64, f64)> = None;
        for &k in &near {
            if let Some(step) = line(nodes[k].at, new) {
                let total = cost_of(&nodes, k) + step;
                if best.is_none_or(|(_, _, b)| total < b) {
                    best = Some((k, step, total));
                }
            }
        }
        let Some((parent, step, total)) = best else {
            continue;
        };
        nodes.push(Node {
            at: new,
            parent,
            step,
        });
        let added = nodes.len() - 1;
        buckets.add(added, new);
        // Rewiring: the near ones that are reached more cheaply through it.
        for &k in &near {
            if k == 0 || k == parent {
                continue;
            }
            if let Some(step) = line(new, nodes[k].at)
                && total + step < cost_of(&nodes, k)
            {
                nodes[k].parent = added;
                nodes[k].step = step;
            }
        }
    }
    if let Some(tree) = tree {
        let branch = |k: usize| [nodes[nodes[k].parent].at, nodes[k].at];
        tree.extend((1..nodes.len()).map(branch));
    }

    // The cheapest way to the goal from a point of the tree.
    let mut end: Option<(usize, f64)> = None;
    for (k, node) in nodes.iter().enumerate() {
        if apart(node.at, to) > BRANCH {
            continue;
        }
        if let Some(step) = line(node.at, to) {
            let total = cost_of(&nodes, k) + step;
            if end.is_none_or(|(_, b)| total < b) {
                end = Some((k, total));
            }
        }
    }
    let (mut k, _) = end.ok_or(NoWay::Closed)?;
    let mut corners = vec![to];
    for _ in 0..nodes.len() {
        corners.push(nodes[k].at);
        if k == 0 {
            break;
        }
        k = nodes[k].parent;
    }
    corners.reverse();
    Ok(keep(densify(&corners)))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A wall across the way at x = 2, from y = -2 to 2.
    fn walled() -> GridMap {
        let mut map = GridMap::around([0.0, 0.0]);
        for i in -20..20 {
            let p = [2.0, f64::from(i) * CELL];
            map.add_ray(p, p, true);
        }
        map
    }

    fn way() -> Way<'static> {
        Way {
            from: [0.0, 0.0],
            to: [4.0, 0.0],
            radius: 0.3,
            current: &[],
            keep_out: &[],
            steep: &[],
            others: &[],
        }
    }

    fn length(path: &[[f64; 2]]) -> f64 {
        path.windows(2).map(|w| apart(w[0], w[1])).sum()
    }

    #[test]
    fn buckets_find_what_a_search_through_all_finds() {
        let mut seed = 9u64;
        let mut random = move || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 33) as f64 / (1u64 << 31) as f64
        };
        let mut buckets = Buckets::new([-3.0, -2.0], [5.0, 4.0]);
        let mut nodes: Vec<Node> = Vec::new();
        let mut near = Vec::new();
        for k in 0..400 {
            // Some outside the squares, and some on a point already there.
            let p = if k % 10 == 9 {
                nodes[k / 2].at
            } else {
                [12.0 * random() - 5.0, 10.0 * random() - 4.0]
            };
            if !nodes.is_empty() {
                let off = |j: usize| apart(nodes[j].at, p);
                let all = (0..nodes.len()).min_by(|&a, &b| off(a).total_cmp(&off(b)));
                assert_eq!(Some(buckets.nearest(&nodes, p)), all);
                let close: Vec<usize> = (0..nodes.len()).filter(|&j| off(j) <= NEAR).collect();
                buckets.near(&nodes, p, &mut near);
                assert_eq!(near, close);
            }
            buckets.add(k, p);
            nodes.push(Node {
                at: p,
                parent: 0,
                step: 0.0,
            });
        }
    }

    /// Every point stays clear of the wall, give or take half a cell.
    fn clear(map: &GridMap, path: &[[f64; 2]]) -> bool {
        path.iter()
            .all(|p| map.occupied().all(|w| apart(*p, w) > 0.2))
    }

    #[test]
    fn every_planner_finds_a_way_around_a_wall() {
        let map = walled();
        for how in Planner::ALL {
            let mut workings = Workings::default();
            let path = plan(&map, how, &way(), Some(&mut workings)).unwrap();
            let name = how.name();
            assert!(path.iter().any(|p| p[1].abs() > 2.2), "{name}");
            assert!(clear(&map, &path), "{name}");
            let last = path.last().unwrap();
            assert!(apart(*last, [4.0, 0.0]) < 1e-9, "{name}");
            // What it tried, for display.
            match how {
                Planner::RrtStar => assert!(!workings.tree.is_empty()),
                _ => assert!(!workings.expanded.is_empty(), "{name}"),
            }
        }
    }

    #[test]
    fn theta_star_is_no_longer_than_a_star() {
        let map = walled();
        let a_star = plan(&map, Planner::AStar, &way(), None).unwrap();
        let theta = plan(&map, Planner::ThetaStar, &way(), None).unwrap();
        let (a_star, theta) = (length(&a_star), length(&theta));
        assert!(theta <= a_star + 1e-9, "{theta} m against {a_star} m");
        // Dijkstra finds a way just as short as A*.
        let even = plan(&map, Planner::Dijkstra, &way(), None).unwrap();
        assert!((length(&even) - a_star).abs() < 0.5);
    }

    #[test]
    fn a_star_by_any_way_plans_as_before() {
        let map = walled();
        let w = way();
        let before = map.plan(w.from, w.to, w.radius, w.current, w.keep_out);
        let mut workings = Workings::default();
        let now = plan(&map, Planner::AStar, &w, Some(&mut workings));
        assert_eq!(before, now);
        assert_eq!(before, plan(&map, Planner::AStar, &w, None));
    }

    #[test]
    fn says_so_when_no_planner_finds_a_way() {
        let mut map = GridMap::around([0.0, 0.0]);
        for i in -400..400 {
            let p = [2.0, f64::from(i) * CELL];
            map.add_ray(p, p, true);
        }
        for how in Planner::ALL {
            let plan = plan(&map, how, &way(), None);
            assert_eq!(plan.err(), Some(NoWay::Closed), "{}", how.name());
        }
    }
}
