//! People and other things that walk back and forth in a scene.

use rapier3d::prelude::*;
use std::f32::consts::{PI, TAU};

/// Something that walks back and forth. People stop instead of walking into a
/// robot, and so does this.
pub(crate) struct Walker {
    pub(super) body: RigidBodyHandle,
    pub(super) from: Vector,
    pub(super) to: Vector,
    pub(super) speed: f32,
    pub(super) radius: f32,
    /// Distance walked so far.
    pub(super) walked: f32,
    /// A person's arms and legs, and the length of two of its steps. Other
    /// things have none, and do not turn.
    pub(super) limbs: Vec<(ColliderHandle, Limb)>,
    pub(super) stride: f32,
    /// The way a person faces, in rad.
    pub(super) yaw: f32,
}

/// How fast a person turns around, in rad/s.
const TURN: f32 = 3.0;

impl Walker {
    /// `robot` is the robot's position and radius.
    pub fn step(&mut self, world: &mut PhysicsWorld, dt: f32, robot: (Vector, f32)) {
        let Some(forward) = self.forward() else {
            return;
        };
        let mut to_robot = robot.0 - world.bodies[self.body].translation();
        to_robot.z = 0.0;
        let close = to_robot.length() < self.radius + robot.1 + 0.4;
        if close && to_robot.dot(forward) > 0.0 {
            return;
        }
        self.walked += self.speed * dt;
        if self.limbs.is_empty() {
            let at = self.at();
            world.bodies[self.body].set_next_kinematic_translation(at);
            return;
        }
        // A person turns to where it walks, and swings its arms and legs.
        let facing = forward.y.atan2(forward.x);
        let turn = (facing - self.yaw + PI).rem_euclid(TAU) - PI;
        self.yaw += turn.clamp(-TURN * dt, TURN * dt);
        let at = Pose::from_parts(self.at(), Rotation::from_rotation_z(self.yaw));
        world.bodies[self.body].set_next_kinematic_position(at);
        let phase = (self.walked / self.stride * TAU).sin();
        for &(id, limb) in &self.limbs {
            let pose = limb.pose(phase);
            world.colliders[id].set_position_wrt_parent(pose);
        }
    }

    /// The way it walks now, or none when it has nowhere to go.
    pub(super) fn forward(&self) -> Option<Vector> {
        let way = self.to - self.from;
        let length = way.length();
        if length < 1e-3 {
            return None;
        }
        let back = self.walked.rem_euclid(2.0 * length) > length;
        Some(way / length * if back { -1.0 } else { 1.0 })
    }

    pub(super) fn at(&self) -> Vector {
        let way = self.to - self.from;
        let length = way.length();
        if length < 1e-3 {
            return self.from;
        }
        let s = self.walked.rem_euclid(2.0 * length);
        let s = if s > length { 2.0 * length - s } else { s };
        self.from + way * (s / length)
    }
}

/// A part of a person, which hangs from a point and swings as it walks.
#[derive(Clone, Copy)]
pub(super) struct Limb {
    /// Where it hangs from, from the middle of the person, which faces x.
    pivot: Vector,
    /// Where its middle is from there, while it hangs straight.
    below: Vector,
    /// How far it swings forward, in rad, at the height of a step.
    pub(super) swing: f32,
}

impl Limb {
    /// `phase` is from -1 to 1 along the step.
    pub(super) fn pose(&self, phase: f32) -> Pose {
        let turn = Rotation::from_rotation_y(-self.swing * phase);
        Pose::from_parts(self.pivot, turn) * Pose::from_translation(self.below)
    }
}

/// A part of a person, and whether it is bare skin, which is warmer.
pub(super) struct Piece {
    pub(super) shape: SharedShape,
    pub(super) color: [f32; 3],
    pub(super) limb: Limb,
    pub(super) skin: bool,
}

const SKINS: [[f32; 3]; 4] = [
    [0.95, 0.80, 0.69],
    [0.82, 0.62, 0.48],
    [0.62, 0.43, 0.30],
    [0.40, 0.27, 0.19],
];
const HAIR: [[f32; 3]; 4] = [
    [0.09, 0.07, 0.06],
    [0.33, 0.21, 0.12],
    [0.78, 0.63, 0.38],
    [0.62, 0.62, 0.62],
];
const TROUSERS: [[f32; 3]; 3] = [[0.18, 0.22, 0.32], [0.20, 0.20, 0.22], [0.42, 0.37, 0.29]];
const SHOES: [f32; 3] = [0.12, 0.11, 0.11];

/// The parts of a person `height` tall: shoes, legs, hips, body, arms, hands,
/// neck, head and hair. The sizes are an adult's, scaled. The colours of skin,
/// hair and trousers differ from person to person, by the shirt and height.
pub(super) fn person(height: f32, shirt: [f32; 3]) -> Vec<Piece> {
    let k = height / 1.8;
    let pick = (shirt.iter().sum::<f32>() * 997.0 + height * 101.0) as usize;
    let skin = SKINS[pick % SKINS.len()];
    let hair = HAIR[pick / 4 % HAIR.len()];
    let trousers = TROUSERS[pick / 16 % TROUSERS.len()];
    // Heights are from the floor here, for an adult of 1.8 m.
    let at = |x: f32, y: f32, z: f32| Vector::new(x, y, z - 0.9) * k;
    let swings = |pivot: Vector, [x, z]: [f32; 2], swing: f32| Limb {
        pivot,
        below: Vector::new(x, 0.0, -z) * k,
        swing,
    };
    let still = |pivot| swings(pivot, [0.0; 2], 0.0);
    let piece = |shape: SharedShape, color: [f32; 3], limb: Limb| Piece {
        shape,
        color,
        limb,
        skin: false,
    };
    let bare = |shape: SharedShape, limb: Limb| Piece {
        skin: true,
        ..piece(shape, skin, limb)
    };
    let mut parts = Vec::new();
    for side in [1.0, -1.0] {
        // Legs, with their shoes.
        let hip = at(0.0, 0.1 * side, 0.92);
        let leg = 0.35 * side;
        let thigh = SharedShape::capsule_z(0.38 * k, 0.075 * k);
        parts.push(piece(thigh, trousers, swings(hip, [0.0, 0.45], leg)));
        let shoe = SharedShape::cuboid(0.13 * k, 0.05 * k, 0.04 * k);
        parts.push(piece(shoe, SHOES, swings(hip, [0.04, 0.88], leg)));
        // Arms swing against the legs: a sleeve, the forearm and the hand.
        let shoulder = at(0.0, 0.22 * side, 1.45);
        let arm = -0.3 * side;
        let sleeve = SharedShape::capsule_z(0.1 * k, 0.055 * k);
        parts.push(piece(sleeve, shirt, swings(shoulder, [0.0, 0.12], arm)));
        let forearm = SharedShape::capsule_z(0.15 * k, 0.042 * k);
        parts.push(bare(forearm, swings(shoulder, [0.02, 0.38], arm)));
        let hand = SharedShape::ball(0.05 * k);
        parts.push(bare(hand, swings(shoulder, [0.04, 0.6], arm)));
    }
    let hips = SharedShape::cuboid(0.1 * k, 0.17 * k, 0.07 * k);
    parts.push(piece(hips, trousers, still(at(0.0, 0.0, 0.97))));
    // Narrower at the waist than at the shoulders.
    let level = |z: f32, depth: f32, width: f32| {
        (0..8).map(move |i| {
            let (sin, cos) = (i as f32 * std::f32::consts::FRAC_PI_4).sin_cos();
            Vector::new(depth * cos, width * sin, z) * k
        })
    };
    let outline: Vec<Vector> = (level(-0.22, 0.1, 0.15).chain(level(0.08, 0.12, 0.18)))
        .chain(level(0.24, 0.1, 0.21))
        .chain(level(0.3, 0.06, 0.12))
        .collect();
    if let Some(body) = SharedShape::convex_hull(&outline) {
        parts.push(piece(body, shirt, still(at(0.0, 0.0, 1.24))));
    }
    let neck = SharedShape::capsule_z(0.03 * k, 0.05 * k);
    parts.push(bare(neck, still(at(0.0, 0.0, 1.57))));
    let head = SharedShape::ball(0.105 * k);
    parts.push(bare(head, still(at(0.01, 0.0, 1.69))));
    // Hair over the top and the back of the head.
    let top = SharedShape::ball(0.1 * k);
    parts.push(piece(top, hair, still(at(-0.03, 0.0, 1.72))));
    parts
}
