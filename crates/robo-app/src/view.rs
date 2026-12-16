//! The 3D view. Robots use z up and Bevy uses y up, so everything hangs under
//! one root that is turned by 90 degrees.

use crate::panel::PANEL_WIDTH;
use crate::session::Session;
use crate::{Options, Show};
use bevy::asset::RenderAssetUsages;
use bevy::camera::{CameraOutputMode, Viewport, visibility::RenderLayers};
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll, MouseScrollUnit};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use bevy::render::render_resource::BlendState;
use bevy::window::PrimaryWindow;
use bevy_egui::{PrimaryEguiContext, input::EguiWantsInput};
use robo_msgs::RobotKind;
use robo_sim::Visual;
use std::f32::consts::FRAC_PI_2;

/// From robot coordinates to Bevy's.
fn to_bevy() -> Quat {
    Quat::from_rotation_x(-FRAC_PI_2)
}

fn point(p: [f64; 3]) -> Vec3 {
    to_bevy() * Vec3::from(p.map(|v| v as f32))
}

#[derive(Component)]
pub struct Root;

#[derive(Component)]
pub struct Shape(usize);

#[derive(Component)]
pub struct Orbit {
    pub target: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
}

/// The shapes of the current scene, and which session they belong to.
#[derive(Resource, Default)]
pub struct Shapes {
    generation: Option<u32>,
    visuals: Vec<Visual>,
}

pub fn setup(mut commands: Commands) {
    commands.spawn((
        Root,
        Transform::from_rotation(to_bevy()),
        Visibility::default(),
    ));
    commands.spawn((
        DirectionalLight {
            illuminance: 9_000.0,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_xyz(6.0, 14.0, 5.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    commands.spawn((
        Camera3d::default(),
        Transform::default(),
        Orbit {
            target: Vec3::ZERO,
            yaw: 0.0,
            pitch: 0.8,
            distance: 10.0,
        },
    ));
    // The panel has a camera of its own, so the 3D view can use the rest.
    commands.spawn((
        PrimaryEguiContext,
        Camera2d,
        RenderLayers::none(),
        Camera {
            order: 1,
            output_mode: CameraOutputMode::Write {
                blend_state: Some(BlendState::ALPHA_BLENDING),
                clear_color: ClearColorConfig::None,
            },
            clear_color: ClearColorConfig::Custom(Color::NONE),
            ..default()
        },
    ));
}

/// Builds the 3D objects when another robot or scene was loaded.
pub fn rebuild(
    mut commands: Commands,
    session: Res<Session>,
    mut shapes: ResMut<Shapes>,
    root: Single<(Entity, Option<&Children>), With<Root>>,
    mut orbit: Single<&mut Orbit>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if shapes.generation == Some(session.generation) {
        return;
    }
    let (root, children) = *root;
    for child in children.into_iter().flatten() {
        commands.entity(*child).despawn();
    }
    shapes.visuals = session.sim().visuals();
    for (i, v) in shapes.visuals.iter_mut().enumerate() {
        let [r, g, b] = v.color;
        let shape = commands
            .spawn((
                Shape(i),
                Mesh3d(meshes.add(mesh(
                    std::mem::take(&mut v.vertices),
                    std::mem::take(&mut v.triangles),
                ))),
                MeshMaterial3d(materials.add(StandardMaterial {
                    base_color: Color::srgb(r, g, b),
                    perceptual_roughness: 0.75,
                    ..default()
                })),
                Transform::default(),
            ))
            .id();
        commands.entity(root).add_child(shape);
    }

    // Look at the whole scene the first time, then leave the camera alone
    // unless the kind of robot asks for another distance.
    let arm = matches!(session.cfg.kind, RobotKind::Arm(_));
    if shapes.generation.is_none() || arm != (orbit.distance < 4.0) {
        **orbit = if arm {
            Orbit {
                target: Vec3::new(0.2, 0.3, 0.0),
                yaw: 0.7,
                pitch: 0.35,
                distance: 2.4,
            }
        } else {
            Orbit {
                target: Vec3::ZERO,
                yaw: 0.0,
                pitch: 0.95,
                distance: 21.0,
            }
        };
    }
    shapes.generation = Some(session.generation);
}

/// Triangles with flat shading, which suits technical shapes.
fn mesh(vertices: Vec<[f32; 3]>, triangles: Vec<[u32; 3]>) -> Mesh {
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, vertices)
    .with_inserted_indices(Indices::U32(triangles.into_iter().flatten().collect()))
    .with_duplicated_vertices()
    .with_computed_flat_normals()
}

pub fn move_shapes(
    session: Res<Session>,
    shapes: Res<Shapes>,
    mut query: Query<(&Shape, &mut Transform)>,
) {
    if shapes.generation != Some(session.generation) {
        return;
    }
    for (shape, mut at) in &mut query {
        let (p, q) = session.sim().pose(shapes.visuals[shape.0].id);
        at.translation = p.into();
        at.rotation = Quat::from_array(q);
    }
}

/// Right button turns, middle button moves, wheel zooms.
pub fn move_camera(
    camera: Single<(&mut Orbit, &mut Transform, &mut Camera), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
    buttons: Res<ButtonInput<MouseButton>>,
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    egui: Res<EguiWantsInput>,
) {
    let (mut orbit, mut at, mut camera) = camera.into_inner();
    if !egui.wants_any_pointer_input() {
        if buttons.pressed(MouseButton::Right) {
            orbit.yaw -= motion.delta.x * 0.006;
            orbit.pitch = (orbit.pitch + motion.delta.y * 0.006).clamp(0.05, FRAC_PI_2 - 0.01);
        }
        if buttons.pressed(MouseButton::Middle) {
            let shift = Vec3::new(-motion.delta.x, 0.0, -motion.delta.y) * orbit.distance * 0.0012;
            let turn = Quat::from_rotation_y(orbit.yaw);
            orbit.target += turn * shift;
        }
        let lines = match scroll.unit {
            MouseScrollUnit::Line => scroll.delta.y,
            MouseScrollUnit::Pixel => scroll.delta.y / 50.0,
        };
        orbit.distance = (orbit.distance * (-0.12 * lines).exp()).clamp(0.5, 80.0);
    }
    let turn = Quat::from_euler(EulerRot::YXZ, orbit.yaw, -orbit.pitch, 0.0);
    *at = Transform::from_translation(orbit.target + turn * Vec3::Z * orbit.distance)
        .with_rotation(turn);

    let left = (PANEL_WIDTH * window.scale_factor()) as u32;
    let (w, h) = (window.physical_width(), window.physical_height());
    camera.viewport = (w > left + 50 && h > 50).then(|| Viewport {
        physical_position: UVec2::new(left, 0),
        physical_size: UVec2::new(w - left, h),
        ..default()
    });
}

/// A left click on the floor sends a wheeled robot or drone there.
pub fn click_goal(
    mut session: ResMut<Session>,
    options: Res<Options>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
    buttons: Res<ButtonInput<MouseButton>>,
    egui: Res<EguiWantsInput>,
) {
    if !buttons.just_pressed(MouseButton::Left)
        || egui.wants_any_pointer_input()
        || session.is_arm()
    {
        return;
    }
    let (camera, at) = *camera;
    if let Some(cursor) = window.cursor_position()
        && let Ok(ray) = camera.viewport_to_world(at, cursor)
        && let Some(hit) = ray.plane_intersection_point(Vec3::ZERO, InfinitePlane3d::new(Vec3::Y))
    {
        let p = to_bevy().inverse() * hit;
        let height = match session.cfg.kind {
            RobotKind::Drone(_) => options.height,
            _ => 0.0,
        };
        session.go([p.x as f64, p.y as f64, height]);
    }
}

/// Laser points, map, path and goal.
pub fn draw_overlays(session: Res<Session>, show: Res<Show>, mut gizmos: Gizmos) {
    if show.map
        && let Some(map) = session.brain().map()
    {
        let color = Color::srgb(0.75, 0.45, 1.0);
        for [x, y] in map.occupied() {
            gizmos.line(point([x, y, 0.01]), point([x, y, 0.12]), color);
        }
    }
    let lidar = match &session.cfg.kind {
        RobotKind::Mobile(m) => Some(m.lidar.position),
        RobotKind::Drone(d) => Some(d.lidar.position),
        RobotKind::Arm(_) => None,
    };
    if show.laser
        && let (Some(scan), Some(odom), Some(lidar)) = (&session.scan, &session.odom, lidar)
    {
        let rot = Quat::from_array(odom.pose.orientation.map(|v| v as f32));
        let base = Vec3::from(odom.pose.position.map(|v| v as f32));
        let place = |p: Vec3| to_bevy() * (base + rot * (Vec3::from(lidar.map(|v| v as f32)) + p));
        let color = Color::srgb(1.0, 0.25, 0.25);
        for [x, y] in scan.hits() {
            let p = Vec3::new(x as f32, y as f32, 0.0);
            gizmos.line(place(p - Vec3::Z * 0.04), place(p + Vec3::Z * 0.04), color);
        }
    }
    if show.path {
        let path = session
            .brain()
            .path()
            .into_iter()
            .map(|p| point(p) + Vec3::Y * 0.02);
        gizmos.linestrip(path, Color::srgb(0.2, 0.95, 0.5));
    }
    if let Some(goal) = session.goal {
        let color = Color::srgb(0.2, 0.95, 0.5);
        let at = point(goal) + Vec3::Y * 0.02;
        if session.is_arm() {
            gizmos.sphere(at, 0.025, color);
        } else {
            for r in [0.12, 0.3] {
                gizmos.circle(
                    Isometry3d::new(at, Quat::from_rotation_x(FRAC_PI_2)),
                    r,
                    color,
                );
            }
            gizmos.line(point([goal[0], goal[1], 0.0]), at + Vec3::Y * 0.5, color);
        }
    }
    let (p, q) = {
        let pose = session.sim().truth().pose;
        (
            pose.position,
            Quat::from_array(pose.orientation.map(|v| v as f32)),
        )
    };
    // Robot axes: x red, y green, z blue.
    for (axis, color) in [
        (Vec3::X, Color::srgb(1.0, 0.3, 0.3)),
        (Vec3::Y, Color::srgb(0.3, 1.0, 0.3)),
        (Vec3::Z, Color::srgb(0.4, 0.5, 1.0)),
    ] {
        let size = if session.is_arm() { 0.2 } else { 0.5 };
        gizmos.line(point(p), point(p) + to_bevy() * (q * axis) * size, color);
    }
}
