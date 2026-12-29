//! Finds out where the robot really is, by laying every laser scan over the
//! map. Wheels slip and feet slide, so without this the error keeps growing.

use crate::GridMap;
use crate::grid::Surfaces;
use nalgebra::{Isometry2, Matrix3, Point2, Vector2, Vector3};

/// How exact one laser point is against the map, in metres. Larger than the
/// scanner's own noise, because neighbouring points have similar errors.
const POINT_ERROR: f64 = 0.05;
/// How far the robot's own measurement may be off between two scans: a little
/// always, and a share of the way. It decides alone where the scan says
/// nothing, such as along a plain corridor.
const SLIP: f64 = 0.1;
const STEP_ERROR: [f64; 2] = [0.002, 0.001]; // m, rad
/// Points farther from the map than this belong to something new.
const NEW: f64 = 0.3;
const MIN_POINTS: usize = 15;

/// Corrects `guess`, the robot's pose on the map. `points` are the laser hits
/// in the robot's frame, `moved` is the robot's own measurement since the last
/// correction. Returns none if too few of them are on the map yet.
pub fn align(
    map: &GridMap,
    points: &[Vector2<f64>],
    guess: Isometry2<f64>,
    moved: Isometry2<f64>,
) -> Option<Isometry2<f64>> {
    let way = moved.translation.vector.norm();
    let turned = moved.rotation.angle().abs();
    let error = STEP_ERROR[0] + SLIP * way;
    let turn_error = STEP_ERROR[1] + SLIP * turned + 0.5 * SLIP * way;
    let trust = Vector3::new(error, error, turn_error).map(|e| 1.0 / (e * e));
    let mut at = guess;
    // The map stays as it is meanwhile: what its walls say is worked out
    // once for each wall cell.
    let mut kept = Surfaces::new();
    for _ in 0..6 {
        let off = guess.translation.vector - at.translation.vector;
        let turn = (at.rotation.inverse() * guess.rotation).angle();
        let mut a = Matrix3::from_diagonal(&trust);
        let mut b = trust.component_mul(&Vector3::new(off.x, off.y, turn));
        let mut used = 0;
        for p in points {
            let arm = at.rotation * p;
            let on_map = at.translation.vector + arm;
            let Some((wall, normal)) = map.surface_kept(on_map, &mut kept) else {
                continue;
            };
            let mut add = |n: Vector2<f64>, share: f64| {
                let error = n.dot(&(wall - on_map));
                // A few wrong matches must not pull the robot away.
                let doubt = 1.0 + (error / POINT_ERROR).powi(2);
                let weight = share / (POINT_ERROR * POINT_ERROR * doubt);
                let j = Vector3::new(n.x, n.y, n.y * arm.x - n.x * arm.y);
                a += weight * j * j.transpose();
                b += weight * error * j;
            };
            if (wall - on_map).norm() > NEW {
                continue;
            }
            used += 1;
            match normal {
                Some(n) => add(n, 1.0),
                // A pole or a corner holds in both directions, but less well.
                None => {
                    add(Vector2::x(), 0.3);
                    add(Vector2::y(), 0.3);
                }
            }
        }
        if used < MIN_POINTS {
            return None;
        }
        let step = a.cholesky()?.solve(&b);
        at.translation.vector += step.xy();
        at.rotation *= nalgebra::UnitComplex::new(step.z);
        if step.norm() < 1e-4 {
            break;
        }
    }
    // A jump is more likely a mistake than a correction.
    let moved = (at.translation.vector - guess.translation.vector).norm();
    let turned = (guess.rotation.inverse() * at.rotation).angle().abs();
    (moved < 0.2 && turned < 0.1).then_some(at)
}

/// Whether the scan says that the robot is not at `at` at all: most of its
/// `points` that land on known ground fall where the map has long been free.
/// Then it was carried away, or slipped far.
pub fn contradicts(map: &GridMap, points: &[Vector2<f64>], at: Isometry2<f64>) -> bool {
    let (mut free, mut known) = (0, 0);
    for p in points {
        let on_map = (at * Point2::from(*p)).coords;
        match map.nearest_wall(on_map) {
            Some((_, wall)) if (wall - on_map).norm() < NEW => known += 1,
            _ if map.is_free([on_map.x, on_map.y]) => {
                free += 1;
                known += 1;
            }
            _ => {}
        }
    }
    known >= 2 * MIN_POINTS && 2 * free > known
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What a scanner at `at` sees in a room of 8 m x 6 m.
    fn room(at: &Isometry2<f64>) -> Vec<Vector2<f64>> {
        let wall = |from: [f64; 2], to: [f64; 2]| {
            (0..60).map(move |i| {
                let s = (i as f64 + 0.5) / 60.0;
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
            .map(|p| at.inverse_transform_point(&p.into()).coords)
            .collect()
    }

    #[test]
    fn finds_back_to_the_right_place() {
        let mut map = GridMap::around([0.0, 0.0]);
        let start = Isometry2::identity();
        for _ in 0..3 {
            for p in room(&start) {
                map.add_ray([0.0, 0.0], p.into(), true);
            }
        }
        let truth = Isometry2::new(Vector2::new(1.0, -0.5), 0.6);
        let seen = room(&truth);
        // One step is never trusted to fix a large error completely.
        let mut at = Isometry2::new(Vector2::new(1.04, -0.53), 0.62);
        for _ in 0..5 {
            at = align(&map, &seen, at, Isometry2::translation(0.1, 0.0)).unwrap();
        }
        let off = (at.translation.vector - truth.translation.vector).norm();
        assert!(off < 0.01, "{off} m off");
        assert!((at.rotation.angle() - 0.6).abs() < 0.005);
    }

    #[test]
    fn says_so_when_there_is_nothing_to_compare() {
        let map = GridMap::around([0.0, 0.0]);
        let at = Isometry2::identity();
        assert!(align(&map, &room(&at), at, at).is_none());
    }
}
