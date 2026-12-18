//! The 3D view. Robots use z up and Bevy uses y up, so everything hangs under
//! one root that is turned by 90 degrees.

use crate::editor::Editor;
use crate::panel::{MENU_HEIGHT, PANEL_WIDTH, STATUS_HEIGHT};
use crate::sensors::{Seen, tint};
use crate::session::Session;
use crate::{Options, Show, ViewMode};
use bevy::asset::RenderAssetUsages;
use bevy::camera::{CameraOutputMode, Viewport, visibility::RenderLayers};
use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll, MouseScrollUnit};
use bevy::light::CascadeShadowConfigBuilder;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use bevy::render::render_resource::BlendState;
use bevy::window::PrimaryWindow;
use bevy_egui::{PrimaryEguiContext, input::EguiWantsInput};
use robo_msgs::RobotKind;
use std::f32::consts::FRAC_PI_2;

/// From robot coordinates to Bevy's.
pub fn to_bevy() -> Quat {
    Quat::from_rotation_x(-FRAC_PI_2)
}

/// More points than this make the view slow, so only some are drawn.
const MOST_POINTS: usize = 20_000;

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
    count: usize,
    /// What the camera was set up for: the reach of an arm, or none.
    view: Option<Option<f64>>,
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
        // Scenes are small, so one shadow map does.
        CascadeShadowConfigBuilder {
            num_cascades: 1,
            maximum_distance: 60.0,
            ..default()
        }
        .build(),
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
        // Text and buttons have smooth edges already.
        Msaa::Off,
        Tonemapping::None,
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
    let visuals = session.sim().visuals();
    shapes.count = visuals.len();
    for (i, v) in visuals.into_iter().enumerate() {
        let [r, g, b] = v.color;
        let shape = commands
            .spawn((
                Shape(i),
                Mesh3d(meshes.add(mesh(v.vertices, v.triangles))),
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
    // unless the robot asks for another distance.
    let reach = session.arm.map(|a| a.reach);
    if shapes.view != Some(reach) {
        shapes.view = Some(reach);
        **orbit = match reach {
            Some(reach) => {
                let r = reach as f32;
                Orbit {
                    target: point(session.sim().truth().pose.position)
                        + Vec3::new(0.2, 0.25, 0.0) * r,
                    yaw: 0.7,
                    pitch: 0.35,
                    distance: 2.0 * r,
                }
            }
            None => Orbit {
                target: Vec3::ZERO,
                yaw: 0.0,
                pitch: 0.95,
                distance: 21.0,
            },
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
    let poses = session.sim().poses();
    for (shape, mut at) in &mut query {
        let Some((p, q)) = poses
            .get(shape.0)
            .copied()
            .filter(|_| poses.len() == shapes.count)
        else {
            continue;
        };
        // Things that stand still cost nothing to draw again.
        let new = Transform::from_translation(p.into()).with_rotation(Quat::from_array(q));
        at.set_if_neq(new);
    }
}

/// Moves the camera close to the robot when asked to.
pub fn look_at_robot(
    session: Res<Session>,
    mut options: ResMut<Options>,
    mut orbit: Single<&mut Orbit>,
) {
    if !std::mem::take(&mut options.look) {
        return;
    }
    let (size, up) = match &session.cfg.kind {
        RobotKind::Mobile(m) => (m.radius(), m.size[2] / 2.0),
        RobotKind::Legged(l) => (l.radius().max(l.size[2] / 2.0), l.size[2] / 2.0),
        RobotKind::Drone(d) => (d.radius(), 0.0),
        RobotKind::Arm(_) => (session.arm.map_or(0.5, |a| 0.5 * a.reach), 0.3),
    };
    let pose = session.sim().truth().pose;
    orbit.target = point(pose.position) + Vec3::Y * up as f32;
    // From the front left of the robot.
    orbit.yaw = pose.yaw() as f32 + 2.2;
    orbit.pitch = 0.4;
    orbit.distance = 4.5 * size as f32;
}

/// Keeps the robot where it is on the screen.
pub fn follow(
    session: Res<Session>,
    show: Res<Show>,
    mut last: Local<Option<(u32, Vec3)>>,
    mut orbit: Single<&mut Orbit>,
) {
    let now = point(session.sim().truth().pose.position);
    let before = last.replace((session.generation, now));
    if let Some((generation, before)) = before
        && show.follow
        && generation == session.generation
    {
        orbit.target += now - before;
    }
}

/// Right button turns, middle button moves, wheel zooms. In Look mode the
/// left button turns too, and moves with Shift: easier on a touchpad.
#[allow(clippy::too_many_arguments)]
pub fn move_camera(
    camera: Single<(&mut Orbit, &mut Transform, &mut Camera), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
    buttons: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    mode: Res<ViewMode>,
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    egui: Res<EguiWantsInput>,
) {
    let (mut orbit, mut at, mut camera) = camera.into_inner();
    if !egui.wants_any_pointer_input() {
        let left = *mode == ViewMode::Look && buttons.pressed(MouseButton::Left);
        let shift = keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]);
        if buttons.pressed(MouseButton::Right) || (left && !shift) {
            orbit.yaw -= motion.delta.x * 0.006;
            orbit.pitch = (orbit.pitch + motion.delta.y * 0.006).clamp(0.05, FRAC_PI_2 - 0.01);
        }
        if buttons.pressed(MouseButton::Middle) || (left && shift) {
            let shift = Vec3::new(-motion.delta.x, 0.0, -motion.delta.y) * orbit.distance * 0.0012;
            let turn = Quat::from_rotation_y(orbit.yaw);
            orbit.target += turn * shift;
        }
        let lines = match scroll.unit {
            MouseScrollUnit::Line => scroll.delta.y,
            MouseScrollUnit::Pixel => scroll.delta.y / 50.0,
        };
        orbit.distance = (orbit.distance * (-0.12 * lines).exp()).clamp(0.15, 80.0);
    }
    let turn = Quat::from_euler(EulerRot::YXZ, orbit.yaw, -orbit.pitch, 0.0);
    *at = Transform::from_translation(orbit.target + turn * Vec3::Z * orbit.distance)
        .with_rotation(turn);

    // Between the panel, the menu bar and the status bar.
    let scale = window.scale_factor();
    let left = (PANEL_WIDTH * scale) as u32;
    let (top, bottom) = ((MENU_HEIGHT * scale) as u32, (STATUS_HEIGHT * scale) as u32);
    let (w, h) = (window.physical_width(), window.physical_height());
    camera.viewport = (w > left + 50 && h > top + bottom + 50).then(|| Viewport {
        physical_position: UVec2::new(left, top),
        physical_size: UVec2::new(w - left, h - top - bottom),
        ..default()
    });
}

/// A left click on the floor sends a wheeled robot or drone there, in the
/// modes for driving and mapping.
#[allow(clippy::too_many_arguments)]
pub fn click_goal(
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    editor: Res<Editor>,
    mode: Res<ViewMode>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
    buttons: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    egui: Res<EguiWantsInput>,
) {
    if !buttons.just_pressed(MouseButton::Left)
        || egui.wants_any_pointer_input()
        || editor.open
        || !matches!(*mode, ViewMode::Drive | ViewMode::Map)
    {
        return;
    }
    // An arm's tool goes to the point under the mouse at the height it has.
    let height = match session.cfg.kind {
        RobotKind::Drone(_) => options.height,
        RobotKind::Arm(_) => options.tool[2],
        _ => 0.0,
    };
    let level = if session.is_arm() { height } else { 0.0 };
    let flat = InfinitePlane3d::new(Vec3::Y);
    let (camera, at) = *camera;
    if let Some(cursor) = window.cursor_position()
        && let Ok(ray) = camera.viewport_to_world(at, cursor)
        && let Some(hit) = ray.plane_intersection_point(Vec3::Y * level as f32, flat)
    {
        let p = to_bevy().inverse() * hit;
        let goal = [p.x as f64, p.y as f64, height];
        if session.is_arm() {
            options.tool = goal;
        }
        if keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]) {
            session.go_later(goal);
        } else {
            session.go(goal);
        }
    }
}

/// Laser points, 3D points, map, path and goal.
pub fn draw_overlays(session: Res<Session>, show: Res<Show>, seen: Res<Seen>, mut gizmos: Gizmos) {
    if show.map {
        let color = Color::srgb(0.75, 0.45, 1.0);
        for &[x, y] in session.view.map.iter() {
            gizmos.line(point([x, y, 0.01]), point([x, y, 0.12]), color);
        }
    }
    let lidar = session.cfg.lidar().map(|l| l.position);
    if show.laser
        && let (Some(scan), Some(pose), Some(lidar)) = (&session.scan, session.pose(), lidar)
    {
        let rot = Quat::from_array(pose.orientation.map(|v| v as f32));
        let base = Vec3::from(pose.position.map(|v| v as f32));
        let place = |p: Vec3| to_bevy() * (base + rot * (Vec3::from(lidar.map(|v| v as f32)) + p));
        let color = Color::srgb(1.0, 0.25, 0.25);
        for [x, y] in scan.hits() {
            let p = Vec3::new(x as f32, y as f32, 0.0);
            gizmos.line(place(p - Vec3::Z * 0.04), place(p + Vec3::Z * 0.04), color);
        }
    }
    if !seen.hide_points {
        let every = seen.points.len().div_ceil(MOST_POINTS).max(1);
        for p in seen.points.iter().step_by(every) {
            let [r, g, b] = tint(p[2]);
            let at = to_bevy() * Vec3::from(*p);
            gizmos.line(at, at + Vec3::Y * 0.025, Color::srgb(r, g, b));
        }
    }
    if show.path {
        let path = (session.view.path.iter()).map(|p| point(*p) + Vec3::Y * 0.02);
        gizmos.linestrip(path, Color::srgb(0.2, 0.95, 0.5));
    }
    for goal in session.later() {
        let at = Isometry3d::new(
            point(goal) + Vec3::Y * 0.02,
            Quat::from_rotation_x(FRAC_PI_2),
        );
        gizmos.circle(at, 0.2, Color::srgb(0.5, 0.8, 0.6));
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
