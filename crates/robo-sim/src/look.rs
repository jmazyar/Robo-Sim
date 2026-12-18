//! What a camera and a 3D lidar on the robot measure, found by casting rays
//! into the world. Robots without them in their file get one each to try out.

use crate::Simulation;
use crate::robots::ROBOT;
use rapier3d::prelude::*;
use robo_msgs::{Camera, Lidar3d};
use std::collections::HashMap;
use std::f32::consts::{PI, TAU};

/// Where a camera sees nothing.
const SKY: [u8; 4] = [178, 200, 222, 255];
/// Light comes from above, a little from the front and the left.
const LIGHT: [f32; 3] = [0.3, 0.2, 0.93];

/// What a camera sees.
#[derive(Clone, Debug, Default)]
pub struct Look {
    pub width: usize,
    pub height: usize,
    /// Red, green, blue and opacity, row by row from the top left.
    pub rgba: Vec<u8>,
    /// How far ahead of the camera each pixel is, in metres, as depth cameras
    /// measure it. 0 where nothing was measured.
    pub depth: Vec<f32>,
    /// Every pixel that was measured, in the world. z is up.
    pub points: Vec<[f32; 3]>,
}

impl Simulation {
    /// What `camera` sees now. The robot itself is not seen.
    pub fn look(&self, camera: &Camera) -> Look {
        let [width, height] = camera.size.map(|v| v.clamp(1, 1024));
        let (origin, rotation) = self.mount(camera.position);
        let turn = rotation * Rotation::from_rotation_y(camera.tilt.to_radians() as f32);
        let focal = width as f32 / 2.0 / (camera.fov.to_radians() as f32 / 2.0).tan();
        let (half_w, half_h) = (width as f32 / 2.0, height as f32 / 2.0);
        let colors: HashMap<ColliderHandle, [f32; 3]> = self.colors.iter().copied().collect();
        let not_self = |_: ColliderHandle, c: &Collider| c.user_data != ROBOT;
        let query = self
            .world
            .query_pipeline_with_filter(QueryFilter::new().predicate(&not_self));
        let light = Vector::from(LIGHT).normalize();
        let range = camera.range as f32;
        let mut look = Look {
            width,
            height,
            ..Default::default()
        };
        for v in 0..height {
            for u in 0..width {
                // x ahead, y left, z up.
                let pixel = Vector::new(focal, half_w - u as f32 - 0.5, half_h - v as f32 - 0.5);
                let along = pixel.normalize();
                let dir = turn * along;
                let hit = query.cast_ray_and_get_normal(&Ray::new(origin, dir), range, true);
                match hit {
                    Some((id, hit)) => {
                        let color = colors.get(&id).copied().unwrap_or([0.6; 3]);
                        let lit = 0.4 + 0.6 * hit.normal.dot(light).max(0.0);
                        let distance = hit.time_of_impact;
                        look.rgba.extend(color.map(|c| (c * lit * 255.0) as u8));
                        look.rgba.push(255);
                        look.depth.push(distance * along.x);
                        look.points.push((origin + dir * distance).to_array());
                    }
                    None => {
                        look.rgba.extend(SKY);
                        look.depth.push(0.0);
                    }
                }
            }
        }
        look
    }

    /// What `lidar` measures now: the points it hits, in the world. z is up.
    pub fn sweep(&self, lidar: &Lidar3d) -> Vec<[f32; 3]> {
        let (origin, rotation) = self.mount(lidar.position);
        let channels = lidar.channels.clamp(1, 128);
        let rays = lidar.rays.clamp(1, 4096);
        let [down, up] = lidar.spread.map(|d| d.to_radians() as f32);
        let not_self = |_: ColliderHandle, c: &Collider| c.user_data != ROBOT;
        let query = self
            .world
            .query_pipeline_with_filter(QueryFilter::new().predicate(&not_self));
        let range = lidar.range as f32;
        let mut out = Vec::new();
        for c in 0..channels {
            let share = c as f32 / (channels - 1).max(1) as f32;
            let pitch = -down + share * (up + down);
            for r in 0..rays {
                let a = -PI + r as f32 * TAU / rays as f32;
                let level = Vector::new(a.cos(), a.sin(), 0.0) * pitch.cos();
                let dir = rotation * (level + Vector::new(0.0, 0.0, pitch.sin()));
                if let Some((_, d)) = query.cast_ray(&Ray::new(origin, dir), range, true) {
                    out.push((origin + dir * d).to_array());
                }
            }
        }
        out
    }

    /// Where something at `position` on the robot is in the world, and how
    /// the robot is turned.
    fn mount(&self, position: [f64; 3]) -> (Vector, Rotation) {
        let (body, height) = self.robot.base();
        let pose = *self.world.bodies[body].position();
        let p = position.map(|v| v as f32);
        let at = pose * Vector::new(p[0], p[1], p[2] - height);
        (at, pose.rotation)
    }
}
