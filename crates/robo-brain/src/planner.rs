//! Finds a collision-free joint path with RRT-Connect: two random trees grow
//! towards each other until they meet. The result is then shortened.

use crate::kinematics::JointLimit;

/// Largest joint change between two collision checks, in rad or m.
const CHECK: f64 = 0.04;
/// Largest joint change per tree branch.
const BRANCH: f64 = 0.25;
const ATTEMPTS: usize = 4000;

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

/// `q` itself, or joint values very close to it.
pub fn nearest_free(q: &[f64], free: impl Fn(&[f64]) -> bool) -> Option<Joints> {
    if free(q) {
        return Some(q.to_vec());
    }
    for step in [0.01, 0.02, 0.04, 0.08] {
        for i in 0..q.len() {
            for side in [step, -step] {
                let mut near = q.to_vec();
                near[i] += side;
                if free(&near) {
                    return Some(near);
                }
            }
        }
    }
    None
}

pub fn plan(
    from: &[f64],
    to: &[f64],
    limits: &[JointLimit],
    free: impl Fn(&[f64]) -> bool,
) -> Option<Vec<Joints>> {
    let clear = |a: &[f64], b: &[f64]| {
        let n = (distance(a, b) / CHECK).ceil().max(1.0) as usize;
        (1..=n).all(|i| free(&blend(a, b, i as f64 / n as f64)))
    };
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
        let path = plan(&[-1.0, 0.0], &[1.0, 0.0], &[limit(), limit()], free).unwrap();
        assert_eq!((path[0][0], path.last().unwrap()[0]), (-1.0, 1.0));
        for w in path.windows(2) {
            assert!((0..=100).all(|i| free(&blend(&w[0], &w[1], i as f64 / 100.0))));
        }
        assert!(
            plan(&[-1.0, 0.0], &[1.0, 0.0], &[limit(), limit()], |q| q[0]
                .abs()
                > 0.2)
            .is_none()
        );
    }
}
