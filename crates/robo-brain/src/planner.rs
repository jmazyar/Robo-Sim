//! Finds a collision-free joint path with RRT-Connect: two random trees grow
//! towards each other until they meet. The result is then shortened.
//!
//! A way between two joint positions is checked at steps so small that no
//! joint moves more than `CHECK` and, given the arm's levers, no point of the
//! arm moves more than `SWEEP`: a long link cannot pass a thin thing between
//! two checks.

use crate::kinematics::JointLimit;
use robo_msgs::ArmPlanner;

/// Largest joint change between two collision checks, in rad or m.
const CHECK: f64 = 0.04;
/// How far any point of the arm may move between two collision checks, in
/// metres. Less than half the distance that the arm keeps from obstacles, so
/// that nothing is passed between two checks.
const SWEEP: f64 = 0.01;
/// Largest joint change per tree branch.
const BRANCH: f64 = 0.25;
const ATTEMPTS: usize = 4000;
/// For RRT*: branches this close to a new one may become its parent or its
/// children.
const NEAR: f64 = 2.0 * BRANCH;
/// For RRT*: how many random joint positions it tries.
const STAR_ATTEMPTS: usize = 500;
/// How often RRT*'s random joint position is the goal itself.
const GOAL_BIAS: f64 = 0.1;

type Joints = Vec<f64>;

struct Tree {
    nodes: Vec<(Joints, usize)>,
}

impl Tree {
    fn nearest(&self, q: &[f64]) -> usize {
        let d = |i: usize| {
            self.nodes[i]
                .0
                .iter()
                .zip(q)
                .map(|(a, b)| (a - b).powi(2))
                .sum::<f64>()
        };
        (0..self.nodes.len())
            .min_by(|&a, &b| d(a).total_cmp(&d(b)))
            .unwrap_or(0)
    }

    /// From the root to node `i`.
    fn path(&self, mut i: usize) -> Vec<Joints> {
        let mut out = vec![self.nodes[i].0.clone()];
        while i != 0 {
            i = self.nodes[i].1;
            out.push(self.nodes[i].0.clone());
        }
        out.reverse();
        out
    }
}

/// `q` itself, or joint values very close to it, no farther beyond `limits`
/// than `q` already is.
pub fn nearest_free(
    q: &[f64],
    limits: &[JointLimit],
    free: impl Fn(&[f64]) -> bool,
) -> Option<Joints> {
    if free(q) {
        return Some(q.to_vec());
    }
    for step in [0.01, 0.02, 0.04, 0.08] {
        for (i, (&v, l)) in q.iter().zip(limits).enumerate() {
            for side in [step, -step] {
                let moved = (v + side).clamp(l.min.min(v), l.max.max(v));
                if moved == v {
                    // At its limit already: no other way to try on this side.
                    continue;
                }
                let mut near = q.to_vec();
                near[i] = moved;
                if free(&near) {
                    return Some(near);
                }
            }
        }
    }
    None
}

/// `levers`: for each joint, how far the arm's farthest point moves at most
/// when it turns by one radian or slides by one metre. Empty: only the
/// joints' steps count.
pub fn plan(
    from: &[f64],
    to: &[f64],
    limits: &[JointLimit],
    levers: &[f64],
    free: impl Fn(&[f64]) -> bool,
) -> Option<Vec<Joints>> {
    let clear = |a: &[f64], b: &[f64]| is_clear(a, b, levers, &free);
    if clear(from, to) {
        return Some(vec![from.to_vec(), to.to_vec()]);
    }
    if !free(from) || !free(to) {
        return None;
    }

    // A fixed random sequence: the same goal always gives the same motion.
    let mut seed = 7u64;
    let mut random = || {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (seed >> 33) as f64 / (1u64 << 31) as f64
    };
    let mut a = Tree {
        nodes: vec![(from.to_vec(), 0)],
    };
    let mut b = Tree {
        nodes: vec![(to.to_vec(), 0)],
    };
    let mut swapped = false;
    let mut found = None;
    for _ in 0..ATTEMPTS {
        let target: Joints = limits
            .iter()
            .map(|l| {
                let (lo, hi) = (l.min.max(-3.2), l.max.min(3.2));
                lo + (hi - lo) * random()
            })
            .collect();
        if let Some(new) = grow(&mut a, &target, &clear) {
            let goal = a.nodes[new].0.clone();
            let mut last = None;
            while let Some(i) = grow(&mut b, &goal, &clear) {
                last = Some(i);
                if distance(&b.nodes[i].0, &goal) < 1e-9 {
                    break;
                }
            }
            if let Some(i) = last.filter(|&i| distance(&b.nodes[i].0, &goal) < 1e-9) {
                let (mut first, mut second) = (a.path(new), b.path(i));
                if swapped {
                    std::mem::swap(&mut first, &mut second);
                }
                second.pop();
                second.reverse();
                first.extend(second);
                found = Some(first);
                break;
            }
        }
        std::mem::swap(&mut a, &mut b);
        swapped = !swapped;
    }
    let mut path = found?;

    // Cut corners.
    for _ in 0..200 {
        if path.len() < 3 {
            break;
        }
        let i = (random() * (path.len() - 2) as f64) as usize;
        let j = i + 2 + (random() * (path.len() - i - 2) as f64) as usize;
        if clear(&path[i], &path[j]) {
            path.drain(i + 1..j);
        }
    }
    Some(path)
}

/// Plans with the chosen method, with `levers` as for `plan`.
pub fn plan_by(
    how: ArmPlanner,
    from: &[f64],
    to: &[f64],
    limits: &[JointLimit],
    levers: &[f64],
    free: impl Fn(&[f64]) -> bool,
) -> Option<Vec<Joints>> {
    match how {
        ArmPlanner::RrtConnect => plan(from, to, limits, levers, free),
        ArmPlanner::Straight => straight(from, to, levers, free),
        ArmPlanner::RrtStar => rrt_star(from, to, limits, levers, free),
    }
}

/// Every joint straight to its goal at once, if nothing is in the way.
pub fn straight(
    from: &[f64],
    to: &[f64],
    levers: &[f64],
    free: impl Fn(&[f64]) -> bool,
) -> Option<Vec<Joints>> {
    is_clear(from, to, levers, &free).then(|| vec![from.to_vec(), to.to_vec()])
}

/// Whether every step from `a` to `b` is free, with `levers` as for `plan`.
/// The steps of `CHECK` come first: they find most things in the way with
/// fewer checks.
pub fn is_clear(a: &[f64], b: &[f64], levers: &[f64], free: &impl Fn(&[f64]) -> bool) -> bool {
    let n = (distance(a, b) / CHECK).ceil().max(1.0) as usize;
    let moves = a.iter().zip(b).map(|(a, b)| (b - a).abs());
    let sweep: f64 = moves.zip(levers).map(|(d, lever)| d * lever).sum();
    // Each of those steps in `k` smaller ones.
    let k = (sweep / SWEEP / n as f64).ceil().max(1.0) as usize;
    let all = n * k;
    // As `blend`, into the same list every time.
    let mut q = Vec::with_capacity(a.len());
    let mut at = |i: usize| {
        let f = i as f64 / all as f64;
        q.clear();
        q.extend(a.iter().zip(b).map(|(a, b)| a + (b - a) * f));
        free(&q)
    };
    if !(1..=n).all(|i| at(i * k)) {
        return false;
    }
    (1..=all).filter(|i| !i.is_multiple_of(k)).all(at)
}

/// RRT*: one tree from the start, which keeps improving its ways. A new
/// branch hangs where the way back to the start is shortest, and branches near
/// it change over to it when that makes their way shorter. It tries a fixed
/// number of random joint positions, with the same random numbers every time.
/// The way is then shortened, as `plan` does. `levers` as for `plan`.
pub fn rrt_star(
    from: &[f64],
    to: &[f64],
    limits: &[JointLimit],
    levers: &[f64],
    free: impl Fn(&[f64]) -> bool,
) -> Option<Vec<Joints>> {
    let clear = |a: &[f64], b: &[f64]| is_clear(a, b, levers, &free);
    if clear(from, to) {
        return Some(vec![from.to_vec(), to.to_vec()]);
    }
    if !free(from) || !free(to) {
        return None;
    }
    let mut seed = 7u64;
    let mut random = || {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (seed >> 33) as f64 / (1u64 << 31) as f64
    };
    // Joint values, the parent, and the way from the parent.
    let mut nodes: Vec<(Joints, usize, f64)> = vec![(from.to_vec(), 0, 0.0)];
    for _ in 0..STAR_ATTEMPTS {
        let target: Joints = if random() < GOAL_BIAS {
            to.to_vec()
        } else {
            limits
                .iter()
                .map(|l| {
                    let (lo, hi) = (l.min.max(-3.2), l.max.min(3.2));
                    lo + (hi - lo) * random()
                })
                .collect()
        };
        let off = |k: usize| distance(&nodes[k].0, &target);
        let nearest = (0..nodes.len())
            .min_by(|&a, &b| off(a).total_cmp(&off(b)))
            .unwrap_or(0);
        let d = off(nearest);
        if d < 1e-9 {
            continue;
        }
        let new = blend(&nodes[nearest].0, &target, (BRANCH / d).min(1.0));
        let near: Vec<usize> = (0..nodes.len())
            .filter(|&k| distance(&nodes[k].0, &new) <= NEAR)
            .collect();
        // The parent that makes the way from the start shortest.
        let mut best: Option<(usize, f64, f64)> = None;
        for &k in &near {
            let step = distance(&nodes[k].0, &new);
            let total = way_to(&nodes, k) + step;
            if best.is_none_or(|(_, _, b)| total < b) && clear(&nodes[k].0, &new) {
                best = Some((k, step, total));
            }
        }
        let Some((parent, step, total)) = best else {
            continue;
        };
        nodes.push((new, parent, step));
        let added = nodes.len() - 1;
        // Rewiring: the near ones that are reached sooner through it.
        for &k in &near {
            if k == 0 || k == parent {
                continue;
            }
            let step = distance(&nodes[added].0, &nodes[k].0);
            if total + step < way_to(&nodes, k) && clear(&nodes[added].0, &nodes[k].0) {
                nodes[k].1 = added;
                nodes[k].2 = step;
            }
        }
    }
    // The shortest way to the goal from a branch of the tree.
    let mut end: Option<(usize, f64)> = None;
    for (k, node) in nodes.iter().enumerate() {
        let step = distance(&node.0, to);
        let total = way_to(&nodes, k) + step;
        if step <= BRANCH && end.is_none_or(|(_, b)| total < b) && clear(&node.0, to) {
            end = Some((k, total));
        }
    }
    let (mut k, _) = end?;
    let mut path = vec![to.to_vec()];
    for _ in 0..nodes.len() {
        path.push(nodes[k].0.clone());
        if k == 0 {
            break;
        }
        k = nodes[k].1;
    }
    path.reverse();

    // Cut corners.
    for _ in 0..200 {
        if path.len() < 3 {
            break;
        }
        let i = (random() * (path.len() - 2) as f64) as usize;
        let j = i + 2 + (random() * (path.len() - i - 2) as f64) as usize;
        if clear(&path[i], &path[j]) {
            path.drain(i + 1..j);
        }
    }
    Some(path)
}

/// How far the way from the root of RRT*'s tree to node `k` is.
fn way_to(nodes: &[(Joints, usize, f64)], mut k: usize) -> f64 {
    let mut sum = 0.0;
    // A tree has no loops, but a wrong one must not hang the arm.
    for _ in 0..nodes.len() {
        if k == 0 {
            break;
        }
        sum += nodes[k].2;
        k = nodes[k].1;
    }
    sum
}

fn grow(tree: &mut Tree, target: &[f64], clear: &impl Fn(&[f64], &[f64]) -> bool) -> Option<usize> {
    let near = tree.nearest(target);
    let from = &tree.nodes[near].0;
    let d = distance(from, target);
    if d < 1e-9 {
        return None;
    }
    let to = if d <= BRANCH {
        target.to_vec()
    } else {
        blend(from, target, BRANCH / d)
    };
    clear(from, &to).then(|| {
        tree.nodes.push((to, near));
        tree.nodes.len() - 1
    })
}

fn distance(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max)
}

/// The share `f` of the way from `a` to `b`.
pub fn blend(a: &[f64], b: &[f64], f: f64) -> Joints {
    a.iter().zip(b).map(|(a, b)| a + (b - a) * f).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_a_way_around() {
        let limit = || JointLimit {
            name: String::new(),
            min: -3.0,
            max: 3.0,
            speed: 1.0,
        };
        // A wall with a gap at the top.
        let free = |q: &[f64]| q[0].abs() > 0.2 || q[1] > 2.0;
        let path = plan(&[-1.0, 0.0], &[1.0, 0.0], &[limit(), limit()], &[], free);
        let path = path.unwrap();
        assert_eq!((path[0][0], path.last().unwrap()[0]), (-1.0, 1.0));
        for w in path.windows(2) {
            assert!((0..=100).all(|i| free(&blend(&w[0], &w[1], i as f64 / 100.0))));
        }
        let wall = |q: &[f64]| q[0].abs() > 0.2;
        let blocked = plan(&[-1.0, 0.0], &[1.0, 0.0], &[limit(), limit()], &[], wall);
        assert!(blocked.is_none());
    }

    fn limits() -> [JointLimit; 2] {
        [-3.0, -3.0].map(|min| JointLimit {
            name: String::new(),
            min,
            max: 3.0,
            speed: 1.0,
        })
    }

    #[test]
    fn a_nearby_start_stays_within_the_limits() {
        // Only beyond the upper limit of the first joint would be free.
        let beyond = |q: &[f64]| q[0] > 3.0;
        assert_eq!(nearest_free(&[2.95, 0.0], &limits(), beyond), None);
        // At the limit is free: it goes no farther.
        let at_limit = |q: &[f64]| q[0] >= 3.0;
        let near = nearest_free(&[2.95, 0.0], &limits(), at_limit);
        assert_eq!(near, Some(vec![3.0, 0.0]));
    }

    #[test]
    fn rrt_star_finds_a_way_around() {
        // A wall with a gap at the top.
        let free = |q: &[f64]| q[0].abs() > 0.2 || q[1] > 2.0;
        let (a, b) = ([-1.0, 0.0], [1.0, 0.0]);
        let path = rrt_star(&a, &b, &limits(), &[], free).unwrap();
        assert_eq!((path[0][0], path.last().unwrap()[0]), (-1.0, 1.0));
        for w in path.windows(2) {
            assert!((0..=100).all(|i| free(&blend(&w[0], &w[1], i as f64 / 100.0))));
        }
        // The same goal gives the same way.
        let again = plan_by(ArmPlanner::RrtStar, &a, &b, &limits(), &[], free);
        assert_eq!(again, Some(path));
        let wall = |q: &[f64]| q[0].abs() > 0.2;
        assert!(rrt_star(&a, &b, &limits(), &[], wall).is_none());
    }

    #[test]
    fn straight_refuses_a_line_that_collides() {
        let free = |q: &[f64]| q[0].abs() > 0.2 || q[1] > 2.0;
        let (a, b) = ([-1.0, 0.0], [1.0, 0.0]);
        let through = plan_by(ArmPlanner::Straight, &a, &b, &limits(), &[], free);
        assert!(through.is_none());
        // Above the wall, the line is free.
        let (a, b) = ([-1.0, 2.5], [1.0, 2.5]);
        let over = plan_by(ArmPlanner::Straight, &a, &b, &limits(), &[], free);
        assert_eq!(over, Some(vec![a.to_vec(), b.to_vec()]));
    }

    #[test]
    fn a_long_link_does_not_pass_a_thin_post_between_checks() {
        // The first joint turns a link 1 m long, the second one 0.5 m long.
        // Their tip, 1.5 m out, must not touch a post 3 cm wide: from 0.24
        // to 0.26 rad of the first joint.
        let free = |q: &[f64]| !(0.24..0.26).contains(&q[0]);
        let (a, b) = ([0.0, 0.0], [0.5, 0.0]);
        // At joint steps alone, 0.038 rad apart, the post falls between two
        // of them.
        assert!(is_clear(&a, &b, &[], &free));
        let line = plan_by(ArmPlanner::Straight, &a, &b, &limits(), &[], free);
        assert!(line.is_some());
        // With steps of at most 1 cm at the tip, it is found.
        let levers = [1.5, 0.5];
        assert!(!is_clear(&a, &b, &levers, &free));
        for how in [ArmPlanner::Straight, ArmPlanner::RrtConnect] {
            assert!(plan_by(how, &a, &b, &limits(), &levers, free).is_none());
        }
        // Where it is not in the way, a straight line is still one line.
        let (a, b) = ([0.3, -1.0], [0.6, 1.0]);
        let over = plan_by(ArmPlanner::Straight, &a, &b, &limits(), &levers, free);
        assert_eq!(over, Some(vec![a.to_vec(), b.to_vec()]));
    }
}
