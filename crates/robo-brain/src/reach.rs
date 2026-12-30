//! Where an arm's tool can reach: which cells of the space around the arm's
//! base its tool point gets to, and in which of them the tool can also point
//! straight down, to pick from above. It takes a second or so, so it is
//! worked out once per arm and tool, away from the screen's work.
//!
//! Joint values are tried at random, the same every time, and each cell that
//! the tool point lands in is marked. Cells where the tool pointed down are
//! then grown into their neighbours, with a small search near the joint
//! values that worked next door. With `compute_with`, joint values where the
//! arm touches something, or itself, do not count: see `Room`.

use crate::collision::ArmBody;
use crate::kinematics::Chain;
use nalgebra::{UnitQuaternion, Vector3};
use robo_msgs::{Arm, Obstacle, Pose};
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::atomic::{AtomicBool, Ordering};

/// A cell that the tool point gets to.
pub const REACH: u8 = 1;
/// A cell where the tool can also point down.
pub const DOWN: u8 = 2;
/// A cell that the search for the tool pointing down has tried already.
/// Never left in a finished map.
const TRIED: u8 = 4;

/// Most cells in a map: a very large arm gets larger cells.
const MOST_CELLS: usize = 2_000_000;
/// How often joint values that touch something may put the tool point in a
/// cell before the cell is given up: no time is lost inside things.
const MOST_MISSES: u8 = 8;

/// How finely and how long to look.
#[derive(Clone, Debug)]
pub struct ReachOptions {
    /// The size of a cell, in metres.
    pub cell: f64,
    /// How many joint values to try at random.
    pub samples: usize,
    /// How far from straight down the tool may point, in radians, and still
    /// count as pointing down.
    pub down_within: f64,
    /// The lowest that the tool and the joints may go, in metres from the
    /// base, so below 0: the table or the floor that the arm stands on.
    pub floor: f64,
}

impl Default for ReachOptions {
    fn default() -> Self {
        Self {
            cell: 0.04,
            samples: 150_000,
            down_within: 0.26,
            floor: -0.01,
        }
    }
}

/// Cells in a box around the arm's base, in the base's frame: x ahead, y to
/// the left and z up, in metres.
#[derive(Clone, Debug, PartialEq)]
pub struct ReachMap {
    /// The size of a cell, in metres.
    pub cell: f64,
    /// The low corner of the first cell: x, y and z.
    pub low: [f64; 3],
    /// How many cells there are along x, y and z.
    pub size: [usize; 3],
    /// `REACH` and `DOWN` for each cell, x first, then y, then z.
    cells: Vec<u8>,
}

impl ReachMap {
    /// An empty map for an arm that reaches `reach` metres from its base,
    /// down to `floor`.
    fn new(cell: f64, reach: f64, floor: f64) -> Self {
        let mut cell = cell.max(0.005);
        loop {
            let half = (reach / cell).ceil() as usize + 1;
            let below = (-floor.min(0.0) / cell).ceil() as usize;
            let size = [2 * half, 2 * half, half + below];
            let count = size.iter().product::<usize>();
            if count <= MOST_CELLS {
                let side = half as f64 * cell;
                return Self {
                    cell,
                    low: [-side, -side, -(below as f64) * cell],
                    size,
                    cells: vec![0; count],
                };
            }
            cell *= 1.25;
        }
    }

    /// What is known of the point `p`: `REACH`, and `DOWN` too if the tool
    /// can point down there. 0 outside the map.
    pub fn at(&self, p: [f64; 3]) -> u8 {
        self.index(p).map_or(0, |i| self.cells[i] & (REACH | DOWN))
    }

    /// The lowest and the highest height of the map, from the base.
    pub fn heights(&self) -> (f64, f64) {
        let top = self.low[2] + self.size[2] as f64 * self.cell;
        (self.low[2], top)
    }

    /// Which level of cells the height `z` is in, if it is in the map.
    pub fn layer(&self, z: f64) -> Option<usize> {
        let k = ((z - self.low[2]) / self.cell).floor();
        let levels = 0.0..self.size[2] as f64;
        levels.contains(&k).then_some(k as usize)
    }

    /// One level, `z` metres above the base: the middle of each cell that
    /// the tool reaches, x and y, and `DOWN` if it can point down there, or
    /// else `REACH`, as it reaches there only at a slant.
    pub fn level(&self, z: f64) -> Vec<([f64; 2], u8)> {
        let Some(k) = self.layer(z) else {
            return Vec::new();
        };
        let [nx, ny, _] = self.size;
        let mut out = Vec::new();
        for j in 0..ny {
            for i in 0..nx {
                let at = self.flat([i, j, k]);
                let v = self.cells[at];
                if v & REACH == 0 {
                    continue;
                }
                let kind = if v & DOWN == 0 { REACH } else { DOWN };
                let [x, y, _] = self.centre(at);
                out.push(([x, y], kind));
            }
        }
        out
    }

    /// The edge of the reach at the height `z`, as lines from x, y to x, y:
    /// the sides of the cells that the tool reaches next to cells that it
    /// does not.
    pub fn outline(&self, z: f64) -> Vec<[[f64; 2]; 2]> {
        let Some(k) = self.layer(z) else {
            return Vec::new();
        };
        let [nx, ny, _] = self.size;
        let reached = |i: usize, j: usize| self.cells[self.flat([i, j, k])] & REACH != 0;
        let c = self.cell;
        let mut out = Vec::new();
        for j in 0..ny {
            for i in 0..nx {
                if !reached(i, j) {
                    continue;
                }
                let x0 = self.low[0] + i as f64 * c;
                let y0 = self.low[1] + j as f64 * c;
                let (x1, y1) = (x0 + c, y0 + c);
                if i == 0 || !reached(i - 1, j) {
                    out.push([[x0, y0], [x0, y1]]);
                }
                if i + 1 == nx || !reached(i + 1, j) {
                    out.push([[x1, y0], [x1, y1]]);
                }
                if j == 0 || !reached(i, j - 1) {
                    out.push([[x0, y0], [x1, y0]]);
                }
                if j + 1 == ny || !reached(i, j + 1) {
                    out.push([[x0, y1], [x1, y1]]);
                }
            }
        }
        out
    }

    /// The cell that the point `p` is in.
    fn index(&self, p: [f64; 3]) -> Option<usize> {
        let mut at = [0; 3];
        for (a, slot) in at.iter_mut().enumerate() {
            let i = ((p[a] - self.low[a]) / self.cell).floor();
            if !(0.0..self.size[a] as f64).contains(&i) {
                return None;
            }
            *slot = i as usize;
        }
        Some(self.flat(at))
    }

    fn flat(&self, [i, j, k]: [usize; 3]) -> usize {
        i + self.size[0] * (j + self.size[1] * k)
    }

    /// The middle of a cell.
    fn centre(&self, at: usize) -> [f64; 3] {
        let [nx, ny, _] = self.size;
        let ijk = [at % nx, (at / nx) % ny, at / (nx * ny)];
        let mut p = [0.0; 3];
        for (a, v) in p.iter_mut().enumerate() {
            *v = self.low[a] + (ijk[a] as f64 + 0.5) * self.cell;
        }
        p
    }

    /// The cells beside a cell, across its six faces, within the map.
    fn neighbours(&self, at: usize) -> [Option<usize>; 6] {
        let [nx, ny, nz] = self.size;
        let [i, j, k] = [at % nx, (at / nx) % ny, at / (nx * ny)];
        let plane = nx * ny;
        [
            (i > 0).then_some(at.wrapping_sub(1)),
            (i + 1 < nx).then_some(at + 1),
            (j > 0).then_some(at.wrapping_sub(nx)),
            (j + 1 < ny).then_some(at + nx),
            (k > 0).then_some(at.wrapping_sub(plane)),
            (k + 1 < nz).then_some(at + plane),
        ]
    }

    /// Marks the cells that the random joint values missed between cells
    /// that they reached: those with at least four of their six neighbours
    /// reached. Not those where the arm touched something, by `misses`.
    fn close(&mut self, misses: &[u8]) {
        let mut holes = Vec::new();
        for (at, v) in self.cells.iter().enumerate() {
            if v & REACH != 0 || misses[at] > 0 {
                continue;
            }
            let around = self.neighbours(at).into_iter().flatten();
            let reached = around.filter(|n| self.cells[*n] & REACH != 0).count();
            if reached >= 4 {
                holes.push(at);
            }
        }
        for at in holes {
            self.cells[at] |= REACH;
        }
    }
}

/// The same fixed random sequence as `Chain::solve` uses, so that the map
/// of an arm is the same every time.
struct Random(u64);

impl Random {
    /// From 0 to 1.
    fn fraction(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 33) as f64 / (1u64 << 31) as f64
    }
}

/// What an arm keeps clear of, for `compute_with`: the things around it,
/// from its base, and its own links, as its brain does.
pub struct Room {
    body: ArmBody,
    floor: bool,
}

impl Room {
    /// For `arm`, whose chain is `chain`, among the things `near` it.
    /// `floor`: whether the plane that its base stands on counts, as for an
    /// arm on a table. Loose things, which it may pick up, do not count.
    pub fn new(arm: &Arm, chain: &Chain, near: &[Obstacle], floor: bool) -> anyhow::Result<Self> {
        let mut body = ArmBody::of(arm, chain)?;
        body.set_obstacles(near);
        Ok(Self { body, floor })
    }

    /// Whether the arm touches nothing with its joints at `q`.
    pub fn is_free(&self, q: &[f64]) -> bool {
        self.body.is_clear(q, self.floor)
    }
}

/// Works out the map of the arm `chain`, starting from the joint values
/// `home`. Returns None as soon as `stop` is set. Nothing is in the way.
pub fn compute(
    chain: &Chain,
    home: &[f64],
    opt: &ReachOptions,
    stop: &AtomicBool,
) -> Option<ReachMap> {
    compute_with(chain, home, opt, stop, |_| true)
}

/// The same, counting only joint values for which `free` holds, such as
/// those where the arm touches nothing: see `Room`.
pub fn compute_with(
    chain: &Chain,
    home: &[f64],
    opt: &ReachOptions,
    stop: &AtomicBool,
    free: impl Fn(&[f64]) -> bool,
) -> Option<ReachMap> {
    // Joints that turn without end go once around; slides add their length
    // to the reach.
    let moving = chain.moving();
    let mut bounds = Vec::with_capacity(chain.limits.len());
    let mut slides = 0.0;
    for (l, &(_, slide)) in chain.limits.iter().zip(&moving) {
        if slide {
            slides += l.min.abs().max(l.max.abs());
            bounds.push((l.min, l.max));
        } else {
            bounds.push((l.min.max(-PI), l.max.min(PI)));
        }
    }
    let mut map = ReachMap::new(opt.cell, chain.reach() + slides, opt.floor);
    let down = -opt.down_within.cos();
    let mut random = Random(1);
    let mut q = vec![0.0; bounds.len()];
    // For each cell: how often joint values that were not free put the tool
    // point there.
    let mut misses = vec![0u8; map.cells.len()];
    // Cells where the tool pointed down, and the joint values that did it.
    let mut open = VecDeque::new();
    for s in 0..opt.samples {
        if s.is_multiple_of(4096) && stop.load(Ordering::Relaxed) {
            return None;
        }
        if s == 0 && home.len() == q.len() {
            q.copy_from_slice(home);
        } else {
            for (v, (lo, hi)) in q.iter_mut().zip(&bounds) {
                *v = lo + (hi - lo) * random.fraction();
            }
        }
        let frames = chain.frames(&q);
        if frames.iter().any(|f| f.translation.vector.z < opt.floor) {
            continue;
        }
        let Some(tool) = frames.last() else {
            continue;
        };
        let p = tool.translation.vector;
        let Some(at) = map.index([p.x, p.y, p.z]) else {
            continue;
        };
        let axis = tool.rotation * Vector3::z();
        let points_down = axis.z <= down;
        let wanted = if points_down { DOWN } else { REACH };
        // Free or not, it would tell nothing new.
        if map.cells[at] & wanted != 0 || misses[at] >= MOST_MISSES {
            continue;
        }
        if !free(&q) {
            misses[at] += 1;
            continue;
        }
        map.cells[at] |= REACH;
        if points_down {
            map.cells[at] |= DOWN;
            open.push_back((at, q.clone()));
        }
    }
    map.close(&misses);
    // Grows the cells where the tool points down into the cells beside
    // them, from joint values that worked next door. This also fills cells
    // that the random joint values missed.
    let mut tries = 0usize;
    while let Some((at, q)) = open.pop_front() {
        let turn = pointing_down(chain.tool(&q).rotation);
        let c = turn.coords;
        let orientation = [c.x, c.y, c.z, c.w];
        for next in map.neighbours(at).into_iter().flatten() {
            if map.cells[next] & (DOWN | TRIED) != 0 {
                continue;
            }
            map.cells[next] |= TRIED;
            tries += 1;
            if tries.is_multiple_of(256) && stop.load(Ordering::Relaxed) {
                return None;
            }
            let goal = Pose {
                position: map.centre(next),
                orientation,
            };
            if let Some(found) = chain.solve_near(&goal, &q)
                && above(chain, &found, opt.floor)
                && free(&found)
            {
                map.cells[next] |= REACH | DOWN;
                open.push_back((next, found));
            }
        }
    }
    for v in &mut map.cells {
        *v &= REACH | DOWN;
    }
    Some(map)
}

/// `turn`, tipped the least that makes its z axis point straight down.
fn pointing_down(turn: UnitQuaternion<f64>) -> UnitQuaternion<f64> {
    let axis = turn * Vector3::z();
    let down = -Vector3::<f64>::z();
    let tip = UnitQuaternion::rotation_between(&axis, &down);
    tip.unwrap_or_else(UnitQuaternion::identity) * turn
}

/// Whether every joint and the tool are at `floor` or above, at the joint
/// values `q`.
fn above(chain: &Chain, q: &[f64], floor: f64) -> bool {
    let frames = chain.frames(q);
    frames.iter().all(|f| f.translation.vector.z >= floor)
}

/// How many values of each joint `stow` tries, between its limits.
const STOW_TRIES: usize = 24;
/// How often `stow` goes over all the joints.
const STOW_ROUNDS: usize = 3;

/// The joint values of the arm's pose "stow": its `poses`' "stow" if its
/// robot file gives one, or else folded in from `home`. Then each joint but
/// the first, from the base out, turns to where the joints and the tool are
/// lowest and nearest to the upright line through the base, while the arm
/// touches neither itself nor the plane that its base stands on.
pub fn stow(arm: &Arm, chain: &Chain) -> Vec<f64> {
    if let Some(q) = arm.pose(robo_msgs::STOW_POSE) {
        return q.to_vec();
    }
    let n = chain.limits.len();
    let home = |k: usize| arm.home.get(k).copied().unwrap_or(0.0);
    let mut q: Vec<f64> = (0..n).map(home).collect();
    let room = Room::new(arm, chain, &[], true).ok();
    let size = |q: &[f64]| -> Option<f64> {
        if room.as_ref().is_some_and(|r| !r.is_free(q)) || !above(chain, q, 0.0) {
            return None;
        }
        let frames = chain.frames(q);
        let spread = frames.iter().map(|f| {
            let p = f.translation.vector;
            p.x.hypot(p.y) + p.z
        });
        Some(spread.sum())
    };
    for _ in 0..STOW_ROUNDS {
        for k in 1..n {
            let l = &chain.limits[k];
            let (low, high) = (l.min.max(-PI), l.max.min(PI));
            let mut best = (size(&q), q[k]);
            for s in 0..=STOW_TRIES {
                let was = q[k];
                q[k] = low + (high - low) * s as f64 / STOW_TRIES as f64;
                let now = size(&q);
                if now.is_some_and(|v| best.0.is_none_or(|b| v < b - 1e-9)) {
                    best = (now, q[k]);
                }
                q[k] = was;
            }
            q[k] = best.1;
        }
    }
    q
}

#[cfg(test)]
mod tests {
    use super::*;
    use robo_msgs::{ObstacleShape, RobotConfig};

    /// Two links that turn about z, flat on the table: 0.5 m, then 0.4 m.
    const FLAT: &str = r#"<robot name="flat">
        <link name="base"/><link name="upper"/><link name="lower"/><link name="tool"/>
        <joint name="one" type="revolute">
            <parent link="base"/><child link="upper"/><axis xyz="0 0 1"/>
            <limit lower="-3.1" upper="3.1" effort="1" velocity="1"/>
        </joint>
        <joint name="two" type="revolute">
            <parent link="upper"/><child link="lower"/><origin xyz="0.5 0 0"/>
            <axis xyz="0 0 1"/>
            <limit lower="-3.1" upper="3.1" effort="1" velocity="1"/>
        </joint>
        <joint name="end" type="fixed">
            <parent link="lower"/><child link="tool"/><origin xyz="0.4 0 0"/>
        </joint>
    </robot>"#;

    fn flat() -> anyhow::Result<Chain> {
        Chain::from_robot(&urdf_rs::read_from_string(FLAT)?, "tool")
    }

    fn map_of(chain: &Chain, opt: &ReachOptions) -> ReachMap {
        let map = compute(chain, &[0.0, 0.0], opt, &AtomicBool::new(false));
        map.expect("not stopped")
    }

    #[test]
    fn the_tool_reaches_within_the_arms_length_and_no_further() -> anyhow::Result<()> {
        let chain = flat()?;
        let reach = chain.reach();
        assert!((reach - 0.9).abs() < 1e-9, "{reach}");
        let map = map_of(&chain, &ReachOptions::default());
        assert_ne!(map.at([0.9 * reach, 0.0, 0.0]) & REACH, 0);
        assert_eq!(map.at([0.0, -0.9 * reach, 0.0]) & REACH, REACH);
        assert_eq!(map.at([1.1 * reach, 0.0, 0.0]), 0);
        assert_eq!(map.at([0.0, 1.1 * reach, 0.0]), 0);
        // It turns flat, so it never points down.
        assert_eq!(map.at([0.9 * reach, 0.0, 0.0]) & DOWN, 0);
        Ok(())
    }

    #[test]
    fn the_map_is_the_same_every_time() -> anyhow::Result<()> {
        let chain = flat()?;
        let opt = ReachOptions {
            samples: 20_000,
            ..ReachOptions::default()
        };
        assert_eq!(map_of(&chain, &opt), map_of(&chain, &opt));
        Ok(())
    }

    #[test]
    fn stopping_gives_no_map() -> anyhow::Result<()> {
        let chain = flat()?;
        let stop = AtomicBool::new(true);
        let opt = ReachOptions::default();
        assert!(compute(&chain, &[0.0, 0.0], &opt, &stop).is_none());
        Ok(())
    }

    #[test]
    fn levels_and_outlines_keep_to_the_cells_reached() -> anyhow::Result<()> {
        let map = map_of(&flat()?, &ReachOptions::default());
        let (_, top) = map.heights();
        assert!(map.level(top + 1.0).is_empty());
        assert!(map.outline(top + 1.0).is_empty());
        let level = map.level(0.0);
        assert!(!level.is_empty());
        assert!(level.iter().all(|(_, kind)| *kind == REACH));
        let outline = map.outline(0.0);
        assert!(!outline.is_empty());
        let half = map.cell / 2.0;
        for [a, b] in outline {
            // Half a cell to each side of the line's middle: one side is
            // reached, the other is not.
            let middle = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
            let upright = a[0] == b[0];
            let across = if upright { [half, 0.0] } else { [0.0, half] };
            let one = [middle[0] - across[0], middle[1] - across[1], 0.0];
            let two = [middle[0] + across[0], middle[1] + across[1], 0.0];
            let reached = [one, two].map(|p| map.at(p) & REACH != 0);
            assert!(reached[0] != reached[1], "{a:?} {b:?}");
        }
        Ok(())
    }

    #[test]
    fn a_six_axis_arm_points_down_in_front_of_it_at_its_base() -> anyhow::Result<()> {
        let file = concat!(env!("CARGO_MANIFEST_DIR"), "/../../robots/arm6.toml");
        let cfg = RobotConfig::load(file)?;
        let arm = cfg.arm().expect("an arm");
        let chain = Chain::of(arm)?;
        // Coarse, so that the test is quick.
        let opt = ReachOptions {
            cell: 0.08,
            samples: 20_000,
            ..ReachOptions::default()
        };
        let map = compute(&chain, &arm.home, &opt, &AtomicBool::new(false));
        let map = map.expect("not stopped");
        assert_eq!(map.at([0.5, 0.0, 0.02]), REACH | DOWN);
        // Nothing beyond the arm's length.
        assert_eq!(map.at([1.2 * chain.reach(), 0.0, 0.3]), 0);
        Ok(())
    }

    #[test]
    fn the_tool_does_not_reach_into_things_in_the_way() -> anyhow::Result<()> {
        let file = concat!(env!("CARGO_MANIFEST_DIR"), "/../../robots/arm6.toml");
        let cfg = RobotConfig::load(file)?;
        let arm = cfg.arm().expect("an arm");
        let chain = Chain::of(arm)?;
        // A box 40 cm wide on the table in front of the arm.
        let block = Obstacle {
            position: [0.5, 0.0, 0.2],
            yaw: 0.0,
            shape: ObstacleShape::Box([0.4; 3]),
            loose: false,
        };
        let room = Room::new(arm, &chain, &[block], true)?;
        let opt = ReachOptions {
            cell: 0.08,
            samples: 20_000,
            ..ReachOptions::default()
        };
        let stop = AtomicBool::new(false);
        let map = compute_with(&chain, &arm.home, &opt, &stop, |q| room.is_free(q));
        let map = map.expect("not stopped");
        assert_eq!(map.at([0.5, 0.0, 0.02]), 0);
        assert_eq!(map.at([0.5, 0.0, 0.2]), 0);
        // Behind the arm, nothing is in the way.
        assert_ne!(map.at([-0.5, 0.0, 0.3]) & REACH, 0);
        Ok(())
    }
}
