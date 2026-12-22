//! Where the robot's parts are, from ROS's `tf` and `tf_static`: every frame
//! has a parent, and a place in it.

use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion};
use robo_msgs::TfMessage;
use std::collections::BTreeMap;

/// The frames that robots usually name their body.
const BASES: [&str; 2] = ["base_footprint", "base_link"];

/// Each frame's parent, and where the frame is in it.
#[derive(Clone, Debug, Default)]
pub struct Frames {
    parents: BTreeMap<String, (String, Isometry3<f64>)>,
}

/// A frame's name without the slash that some robots put in front.
fn plain(name: &str) -> &str {
    name.trim_start_matches('/')
}

impl Frames {
    /// Takes over what `msg` says. Newer places replace older ones.
    pub fn add(&mut self, msg: &TfMessage) {
        for t in &msg.transforms {
            let [x, y, z] = t.transform.translation;
            let [i, j, k, w] = t.transform.rotation;
            let turn = Quaternion::new(w, i, j, k);
            let (child, parent) = (plain(&t.child_frame_id), plain(&t.header.frame_id));
            let fine = [x, y, z, i, j, k, w].iter().all(|v| v.is_finite());
            if !fine || turn.norm() < 0.5 || child.is_empty() || parent.is_empty() {
                continue;
            }
            let turn = UnitQuaternion::from_quaternion(turn);
            let place = Isometry3::from_parts(Translation3::new(x, y, z), turn);
            let entry = (parent.to_owned(), place);
            self.parents.insert(child.to_owned(), entry);
        }
    }

    pub fn is_empty(&self) -> bool {
        self.parents.is_empty()
    }

    /// Where `frame` is in `base`, if `base` is `frame` itself or one of its
    /// parents, grandparents and so on.
    pub fn place(&self, frame: &str, base: &str) -> Option<Isometry3<f64>> {
        let (mut name, base) = (plain(frame), plain(base));
        let mut place = Isometry3::identity();
        // Also ends a tree that is broken into a loop.
        for _ in 0..=self.parents.len() {
            if name == base {
                return Some(place);
            }
            let (parent, inner) = self.parents.get(name)?;
            place = *inner * place;
            name = parent.as_str();
        }
        None
    }

    /// Every frame below `base`: its name, its parent's, and where it is in
    /// `base`.
    pub fn below(&self, base: &str) -> Vec<(&str, &str, Isometry3<f64>)> {
        let mut out = Vec::new();
        for (name, (parent, _)) in &self.parents {
            if name.as_str() == plain(base) {
                continue;
            }
            if let Some(place) = self.place(name, base) {
                out.push((name.as_str(), parent.as_str(), place));
            }
        }
        out
    }

    /// The robot's body frame: `preferred`, such as the child frame of its
    /// odometry, if it is known, or else base_footprint or base_link.
    pub fn base<'a>(&'a self, preferred: &'a str) -> &'a str {
        let known = |name: &str| {
            let parent = |(p, _): &(String, Isometry3<f64>)| *p == *name;
            self.parents.contains_key(name) || self.parents.values().any(parent)
        };
        let preferred = plain(preferred);
        if !preferred.is_empty() && known(preferred) {
            return preferred;
        }
        BASES.into_iter().find(|&b| known(b)).unwrap_or(BASES[1])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robo_msgs::{Header, Transform, TransformStamped};
    use std::f64::consts::FRAC_PI_2;

    fn link(parent: &str, child: &str, at: [f64; 3], yaw: f64) -> TransformStamped {
        TransformStamped {
            header: Header::new(0.0, parent),
            child_frame_id: child.into(),
            transform: Transform {
                translation: at,
                rotation: [0.0, 0.0, (yaw / 2.0).sin(), (yaw / 2.0).cos()],
            },
        }
    }

    #[test]
    fn places_add_up_along_the_tree() {
        let mut frames = Frames::default();
        frames.add(&TfMessage {
            transforms: vec![
                link("odom", "base_footprint", [5.0, 0.0, 0.0], 0.0),
                link("base_footprint", "base_link", [0.0, 0.0, 0.1], 0.0),
                // Turned left by a quarter, then 0.2 m ahead of that.
                link("/base_link", "laser_mount", [0.3, 0.0, 0.2], FRAC_PI_2),
                link("laser_mount", "laser", [0.2, 0.0, 0.0], 0.0),
            ],
        });
        assert_eq!(frames.base(""), "base_footprint");
        assert_eq!(frames.base("base_link"), "base_link");
        let laser = frames.place("laser", "base_footprint").unwrap();
        let at = laser.translation.vector;
        assert!(
            (at - nalgebra::Vector3::new(0.3, 0.2, 0.3)).norm() < 1e-4,
            "{at}"
        );
        assert!(frames.place("odom", "base_link").is_none());
        let below: Vec<&str> = (frames.below("base_link").iter())
            .map(|(name, _, _)| *name)
            .collect();
        assert_eq!(below, ["laser", "laser_mount"]);
    }

    #[test]
    fn a_loop_does_not_hang() {
        let mut frames = Frames::default();
        frames.add(&TfMessage {
            transforms: vec![
                link("a", "b", [1.0, 0.0, 0.0], 0.0),
                link("b", "a", [1.0, 0.0, 0.0], 0.0),
            ],
        });
        assert!(frames.place("a", "c").is_none());
    }
}
