//! The robots' lights in the 3D view: lamps and spots light up the scene,
//! and LEDs glow as small spheres. They are made once for each simulation,
//! set again only when a light is switched or coloured, and moved only when
//! something moved. Only a few cast shadows, which cost the most to draw.

use crate::library::Graphics;
use crate::panel::Files;
use crate::session::Session;
use crate::view::to_bevy;
use bevy::light::NotShadowCaster;
use bevy::prelude::*;
use robo_msgs::LightKind;
use robo_sim::LightState;
use std::f32::consts::FRAC_PI_2;

/// The most lights that cast shadows, with full graphics.
const MOST_SHADOWS: usize = 2;
/// How far lamps and spots light, in metres.
const REACH: f32 = 20.0;
/// The radius that an LED is drawn with, in metres.
const LED: f32 = 0.015;

/// The `k`th light of the `robot`th robot.
#[derive(Component)]
pub struct Lamp {
    robot: usize,
    k: usize,
}

/// What the lights were made, set and placed for.
#[derive(Default)]
pub struct Made {
    /// The simulation, how many robots it had, and the graphics.
    of: Option<(u32, usize, Graphics)>,
    /// The simulation's count of light changes when they were set.
    changes: Option<u64>,
    /// Its count of moves when they were placed.
    moves: Option<u64>,
}

type Lamps<'w, 's> = Query<
    'w,
    's,
    (
        Entity,
        &'static Lamp,
        &'static mut Transform,
        &'static mut Visibility,
        Option<&'static mut SpotLight>,
        Option<&'static mut PointLight>,
    ),
>;

/// Makes, sets and places the robots' lights.
pub fn lamps(
    mut commands: Commands,
    session: Res<Session>,
    files: Res<Files>,
    mut made: Local<Made>,
    mut lamps: Lamps,
    (mut meshes, mut materials): (ResMut<Assets<Mesh>>, ResMut<Assets<StandardMaterial>>),
) {
    let sim = session.sim();
    let graphics = files.1.graphics;
    let of = (session.generation, sim.robots(), graphics);
    if made.of != Some(of) {
        for (old, ..) in &lamps {
            commands.entity(old).despawn();
        }
        let mut shadows = 0;
        for i in 0..sim.robots() {
            for (k, light) in sim.lights_of(i).iter().enumerate() {
                let casts = graphics == Graphics::Full
                    && light.kind != LightKind::Led
                    && shadows < MOST_SHADOWS;
                shadows += usize::from(casts);
                let lamp = Lamp { robot: i, k };
                let hidden = (Transform::default(), Visibility::Hidden);
                match light.kind {
                    LightKind::Spot => {
                        let spot = SpotLight {
                            range: REACH,
                            shadow_maps_enabled: casts,
                            ..default()
                        };
                        commands.spawn((lamp, spot, hidden));
                    }
                    LightKind::Lamp => {
                        let point = PointLight {
                            range: REACH,
                            shadow_maps_enabled: casts,
                            ..default()
                        };
                        commands.spawn((lamp, point, hidden));
                    }
                    LightKind::Led => {
                        let glow = MeshMaterial3d(materials.add(glowing(light)));
                        let ball = Mesh3d(meshes.add(Sphere::new(LED)));
                        commands.spawn((lamp, ball, glow, NotShadowCaster, hidden));
                    }
                }
            }
        }
        // They are set and placed once they are there, in the next frame.
        *made = Made {
            of: Some(of),
            ..default()
        };
        return;
    }
    let changes = sim.lights_changed();
    if made.changes != Some(changes) {
        for (entity, lamp, _, mut visible, spot, point) in &mut lamps {
            let Some(light) = sim.lights_of(lamp.robot).get(lamp.k) else {
                continue;
            };
            let colour = Color::srgb_u8(light.colour[0], light.colour[1], light.colour[2]);
            let lumens = (light.lumens * light.brightness) as f32;
            if let Some(mut spot) = spot {
                let half = (light.cone as f32 / 2.0).to_radians();
                spot.color = colour;
                spot.intensity = lumens;
                spot.outer_angle = half;
                spot.inner_angle = 0.8 * half;
            }
            if let Some(mut point) = point {
                point.color = colour;
                point.intensity = lumens;
            }
            // An LED that is off still shows, dark.
            let led = light.kind == LightKind::Led;
            if led {
                let glow = MeshMaterial3d(materials.add(glowing(light)));
                commands.entity(entity).insert(glow);
            }
            let shown = if light.on || led {
                Visibility::Inherited
            } else {
                Visibility::Hidden
            };
            visible.set_if_neq(shown);
        }
        made.changes = Some(changes);
    }
    let moves = sim.moves();
    if made.moves != Some(moves) {
        // Spots shine along their -z, the simulation's lights along x.
        let ahead = Quat::from_rotation_y(-FRAC_PI_2);
        for (_, lamp, mut at, ..) in &mut lamps {
            let Some((p, q)) = sim.light_place_of(lamp.robot, lamp.k) else {
                continue;
            };
            let placed = Transform {
                translation: to_bevy() * Vec3::from_array(p),
                rotation: to_bevy() * Quat::from_array(q) * ahead,
                ..default()
            };
            at.set_if_neq(placed);
        }
        made.moves = Some(moves);
    }
}

/// How an LED looks: glowing in its colour while it is on, dark while off.
fn glowing(light: &LightState) -> StandardMaterial {
    let [r, g, b] = light.colour;
    let colour = Color::srgb_u8(r, g, b);
    if !light.on {
        return StandardMaterial {
            base_color: Color::srgb(0.08, 0.08, 0.08),
            ..default()
        };
    }
    StandardMaterial {
        base_color: colour,
        emissive: LinearRgba::from(colour) * (4.0 * light.brightness as f32),
        ..default()
    }
}
