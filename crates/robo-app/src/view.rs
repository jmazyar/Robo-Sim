//! The 3D view. Robots use z up and Bevy uses y up, so everything hangs under
//! one root that is turned by 90 degrees.

use crate::displays::{DEPTH_COLOUR, Displays, LIDAR_COLOUR};
use crate::editor::Editor;
use crate::library::Graphics;
use crate::mount::Mount;
use crate::panel::Files;
use crate::route::{Route, RoutePlan};
use crate::sensors::{Seen, tint};
use crate::session::Session;
use crate::{Options, Show};
use bevy::asset::RenderAssetUsages;
use bevy::camera::{CameraOutputMode, visibility::RenderLayers};
use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll, MouseScrollUnit};
use bevy::light::CascadeShadowConfigBuilder;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use bevy::render::render_resource::BlendState;
use bevy::window::PrimaryWindow;
use bevy_egui::{EguiContexts, PrimaryEguiContext, egui, input::EguiWantsInput};
use robo_link::Costmap;
use robo_msgs::{Pose, RobotKind};
use robo_sim::scene::{Place, Zone};
use robo_sim::suite::Goal;
use std::collections::HashMap;
use std::f32::consts::FRAC_PI_2;
use std::hash::{DefaultHasher, Hash, Hasher};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// From robot coordinates to Bevy's.
pub fn to_bevy() -> Quat {
    Quat::from_rotation_x(-FRAC_PI_2)
}

/// x red, y green and z blue, as everywhere in ROS.
const AXES: [(Vec3, Color); 3] = [
    (Vec3::X, Color::srgb(1.0, 0.3, 0.3)),
    (Vec3::Y, Color::srgb(0.3, 1.0, 0.3)),
    (Vec3::Z, Color::srgb(0.4, 0.5, 1.0)),
];

/// More points than this make the view slow, so only some are drawn.
const MOST_POINTS: usize = 20_000;

/// With light graphics, larger meshes are drawn with fewer triangles.
pub(crate) const MOST_TRIANGLES: usize = 4_000;

fn point(p: [f64; 3]) -> Vec3 {
    to_bevy() * Vec3::from(p.map(|v| v as f32))
}

#[derive(Component)]
pub struct Root;

#[derive(Component)]
pub struct Shape(usize);

/// The light that casts shadows.
#[derive(Component)]
pub struct Sun;

/// The large overlays. They are kept between frames, and drawn again only
/// when what they show has changed.
#[derive(Component, Clone, Copy, PartialEq, Eq)]
pub enum Kept {
    Grid,
    Map,
    Costmaps,
    Points,
    Clouds,
    /// The route's spots, and lines from stop to stop.
    Route,
    /// The places and zones.
    Marks,
}

/// What the kept overlays show now.
#[derive(Default)]
pub struct Drawn {
    /// The size of the floor.
    grid: Option<[f32; 2]>,
    map: Option<Arc<Vec<[f64; 2]>>>,
    costmaps: [Option<Arc<Costmap>>; 2],
    /// When the points were measured.
    points: Option<Instant>,
    /// The point clouds' version.
    clouds: u64,
    /// The route's version, and the session whose places it goes to.
    route: Option<(u64, u32)>,
    /// The places and zones, of the scene in the editor while it is open.
    places: Vec<Place>,
    zones: Vec<Zone>,
}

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
    pub count: usize,
    /// What the camera was set up for: the reach of an arm, or none.
    view: Option<Option<f64>>,
    graphics: Option<Graphics>,
    /// Drawn, and in the models before they were made lighter.
    pub triangles: usize,
    pub detailed: usize,
    /// Different meshes and paints, which the shapes share.
    pub meshes: usize,
    pub paints: usize,
}

/// How often the app draws, for Help > About.
#[derive(Resource, Default)]
pub struct Pace {
    frames: u32,
    since: Option<Instant>,
    /// Frames in the last full second.
    pub per_second: u32,
}

pub fn count_frames(mut pace: ResMut<Pace>) {
    let now = Instant::now();
    let since = *pace.since.get_or_insert(now);
    pace.frames += 1;
    if now - since >= Duration::from_secs(1) {
        pace.per_second = pace.frames;
        pace.frames = 0;
        pace.since = Some(now);
    }
}

pub fn setup(mut commands: Commands, mut drawings: ResMut<Assets<GizmoAsset>>) {
    commands.spawn((
        Root,
        Transform::from_rotation(to_bevy()),
        Visibility::default(),
    ));
    let layers = [
        Kept::Grid,
        Kept::Map,
        Kept::Costmaps,
        Kept::Points,
        Kept::Clouds,
        Kept::Route,
        Kept::Marks,
    ];
    for layer in layers {
        let gizmo = Gizmo {
            handle: drawings.add(GizmoAsset::new()),
            ..default()
        };
        commands.spawn((layer, gizmo));
    }
    commands.spawn((
        Sun,
        DirectionalLight {
            illuminance: 9_000.0,
            ..default()
        },
        // Scenes are small, so one shadow map does, when shadows are chosen.
        CascadeShadowConfigBuilder {
            num_cascades: 1,
            maximum_distance: 60.0,
            ..default()
        }
        .build(),
        Transform::from_xyz(6.0, 14.0, 5.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    // A weak light from the other side, so that sides away from the sun still
    // show their shape. It costs nearly nothing, as it casts no shadows.
    commands.spawn((
        DirectionalLight {
            illuminance: 2_500.0,
            ..default()
        },
        Transform::from_xyz(-8.0, 6.0, -6.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    commands.spawn((
        Camera3d::default(),
        // Needs no lookup tables, so the app is smaller and starts faster.
        Tonemapping::SomewhatBoringDisplayTransform,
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

/// Shadows and smooth edges cost the most, so they are drawn only when chosen.
pub fn graphics(
    files: Res<Files>,
    mut light: Single<&mut DirectionalLight, With<Sun>>,
    mut msaa: Single<&mut Msaa, With<Camera3d>>,
) {
    let full = files.1.graphics == Graphics::Full;
    if light.shadow_maps_enabled != full {
        light.shadow_maps_enabled = full;
    }
    let edges = if full { Msaa::Sample4 } else { Msaa::Off };
    if **msaa != edges {
        **msaa = edges;
    }
}

/// Builds the 3D objects when another robot or scene was loaded.
#[allow(clippy::too_many_arguments)] // a system, which gets what it needs
pub fn rebuild(
    mut commands: Commands,
    session: Res<Session>,
    mut shapes: ResMut<Shapes>,
    root: Single<(Entity, Option<&Children>), With<Root>>,
    mut orbit: Single<&mut Orbit>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    files: Res<Files>,
) {
    let graphics = files.1.graphics;
    if shapes.generation == Some(session.generation) && shapes.graphics == Some(graphics) {
        return;
    }
    let (root, children) = *root;
    for child in children.into_iter().flatten() {
        commands.entity(*child).despawn();
    }
    let visuals = session.sim().visuals();
    shapes.count = visuals.len();
    shapes.triangles = 0;
    shapes.detailed = 0;
    // Shapes of one colour share their paint, and shapes of one form their
    // mesh, so that the graphics card holds each only once.
    let mut paints = HashMap::new();
    let mut forms = HashMap::new();
    for (i, v) in visuals.into_iter().enumerate() {
        let [r, g, b] = v.color;
        let key = v.color.map(f32::to_bits);
        let paint = paints.entry(key).or_insert_with(|| {
            materials.add(StandardMaterial {
                base_color: Color::srgb(r, g, b),
                perceptual_roughness: 0.75,
                ..default()
            })
        });
        shapes.detailed += v.triangles.len();
        let (vertices, triangles) = match graphics {
            Graphics::Light => crate::lighter::simplify(v.vertices, v.triangles, MOST_TRIANGLES),
            Graphics::Full => (v.vertices, v.triangles),
        };
        shapes.triangles += triangles.len();
        let form = forms
            .entry(fingerprint(&vertices, &triangles))
            .or_insert_with(|| meshes.add(mesh(vertices, triangles)));
        let shape = commands
            .spawn((
                Shape(i),
                Mesh3d(form.clone()),
                MeshMaterial3d(paint.clone()),
                Transform::default(),
            ))
            .id();
        commands.entity(root).add_child(shape);
    }
    shapes.meshes = forms.len();
    shapes.paints = paints.len();

    // Look at the whole scene the first time, then leave the camera alone
    // unless the robot asks for another distance.
    let reach = session.arm.map(|a| a.reach);
    if shapes.view != Some(reach) {
        shapes.view = Some(reach);
        **orbit = home(&session);
    }
    shapes.generation = Some(session.generation);
    shapes.graphics = Some(graphics);
}

/// The view of the whole scene, or of an arm's reach: where the camera
/// starts, and where a double-click on the view takes it back.
pub fn home(session: &Session) -> Orbit {
    match session.arm.map(|a| a.reach) {
        Some(reach) => {
            let r = reach as f32;
            Orbit {
                target: point(session.true_pose().position) + Vec3::new(0.2, 0.25, 0.0) * r,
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
    }
}

/// Triangles with flat shading, which suits technical shapes.
/// The same for meshes with the same corners and triangles.
fn fingerprint(vertices: &[[f32; 3]], triangles: &[[u32; 3]]) -> (u64, usize, usize) {
    let mut hasher = DefaultHasher::new();
    for v in vertices {
        v.map(f32::to_bits).hash(&mut hasher);
    }
    triangles.hash(&mut hasher);
    (hasher.finish(), vertices.len(), triangles.len())
}

pub(crate) fn mesh(vertices: Vec<[f32; 3]>, triangles: Vec<[u32; 3]>) -> Mesh {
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
    mut squashed: Local<Vec<(usize, f32)>>,
    mut placed: Local<Option<(u32, u64)>>,
) {
    if shapes.generation != Some(session.generation) {
        return;
    }
    let sim = session.sim();
    // Nothing moved since the shapes were placed, and they were not made
    // again. A real robot's twin is placed in every frame.
    let now = (session.generation, sim.moves());
    if *placed == Some(now) && !shapes.is_changed() && !session.is_real() {
        return;
    }
    let poses = sim.poses();
    if poses.len() == shapes.count {
        *placed = Some(now);
    }
    // A sitting robot's box is lower: for each robot that sits, its box and
    // the share of its height.
    squashed.clear();
    squashed.extend((0..sim.robots()).filter_map(|i| sim.squash_of(i)));
    for (shape, mut at) in &mut query {
        let Some((p, q)) = poses
            .get(shape.0)
            .copied()
            .filter(|_| poses.len() == shapes.count)
        else {
            continue;
        };
        // Things that stand still cost nothing to draw again.
        let mut new = Transform::from_translation(p.into()).with_rotation(Quat::from_array(q));
        if let Some((_, share)) = squashed.iter().find(|s| s.0 == shape.0) {
            new.scale.z = *share;
        }
        at.set_if_neq(new);
    }
}

/// Moves the camera close to the robot when asked to.
pub fn look_at_robot(
    session: Res<Session>,
    mut options: ResMut<Options>,
    mut orbit: Single<&mut Orbit>,
) {
    // Read first, so that the options count as changed only when asked.
    if !options.look {
        return;
    }
    options.look = false;
    let (size, up) = match &session.cfg.kind {
        RobotKind::Mobile(m) => (m.radius(), m.size[2] / 2.0),
        RobotKind::Legged(l) => (l.radius().max(l.size[2] / 2.0), l.size[2] / 2.0),
        RobotKind::Drone(d) => (d.radius(), 0.0),
        RobotKind::Arm(_) => (session.arm.map_or(0.5, |a| 0.5 * a.reach), 0.3),
    };
    let pose = session.true_pose();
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
    let now = point(session.true_pose().position);
    let before = last.replace((session.generation, now));
    if let Some((generation, before)) = before
        && show.follow
        && generation == session.generation
    {
        orbit.target += now - before;
    }
}

/// How far the mouse moves, in pixels, before a click becomes a drag.
const DRAG: f32 = 5.0;

/// Two clicks closer in time than this are a double-click.
const DOUBLE_CLICK: Duration = Duration::from_millis(400);

/// The click that sends the robot somewhere, and the one that adds a stop.
#[cfg(target_os = "macos")]
pub const SEND: &str = "Cmd+click";
#[cfg(not(target_os = "macos"))]
pub const SEND: &str = "Ctrl+click";
#[cfg(target_os = "macos")]
pub const AIM: &str = "Cmd+drag";
#[cfg(not(target_os = "macos"))]
pub const AIM: &str = "Ctrl+drag";
#[cfg(target_os = "macos")]
pub const ADD_STOP: &str = "Cmd+Shift+click";
#[cfg(not(target_os = "macos"))]
pub const ADD_STOP: &str = "Ctrl+Shift+click";

/// Right button turns, middle button moves, wheel zooms. A drag with the left
/// button turns too, and moves with Shift: easier on a touchpad. A click
/// without a drag is left to [`click_goal`]; a double-click shows the whole
/// scene again, as at the start.
#[allow(clippy::too_many_arguments)]
pub fn move_camera(
    camera: Single<(&mut Orbit, &mut Transform, &Camera), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
    buttons: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    editor: Res<Editor>,
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    egui: Res<EguiWantsInput>,
    options: Res<Options>,
    seen: Res<Seen>,
    session: Res<Session>,
    show: Res<Show>,
    mount: Res<Mount>,
    route: Res<Route>,
    mut pressed: Local<Option<(Vec2, bool)>>,
    mut clicked: Local<Option<(Instant, Vec2)>>,
) {
    let (mut orbit, mut at, camera) = camera.into_inner();
    // The Sensors window may be docked in front of the view: its wheel and
    // drags are its own.
    let over = over_view(camera, &window, &egui) && !seen.has_mouse();
    // Where the left button went down, and whether it was dragged since.
    // Not while a sensor's handle is dragged, in [`crate::mount::drag`].
    let busy = mount.busy();
    let free = !editor.open && !options.place_robot && !route.marking && !busy;
    // A drag with Ctrl (Cmd on a Mac) is for the goal, in [`click_goal`].
    let command = keys.any_pressed(COMMAND);
    // A click without a drag, as the button comes up: two of them close
    // together, at about the same place, show the whole scene again.
    // Not while a click sends the robot, or adds a spot, from the toolbar:
    // two quick goals.
    let clicks = show.click_to_send || route.marking;
    let click = buttons.just_released(MouseButton::Left) && over && !clicks;
    if click && let Some((from, false)) = *pressed {
        let again = clicked.is_some_and(|(when, at)| {
            when.elapsed() < DOUBLE_CLICK && at.distance(from) < DRAG * 2.0
        });
        if again {
            *orbit = home(&session);
            *clicked = None;
        } else {
            *clicked = Some((Instant::now(), from));
        }
    }
    if !free || !buttons.pressed(MouseButton::Left) {
        *pressed = None;
    } else if buttons.just_pressed(MouseButton::Left) && over && !command {
        *pressed = window.cursor_position().map(|p| (p, false));
    }
    if let Some((from, dragged)) = &mut *pressed
        && let Some(now) = window.cursor_position()
    {
        *dragged |= now.distance(*from) > DRAG;
    }
    if over && !busy {
        let left = matches!(*pressed, Some((_, true)));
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
    // Written only when it changes, so that a still view costs nothing.
    let new = Transform::from_translation(orbit.target + turn * Vec3::Z * orbit.distance)
        .with_rotation(turn);
    at.set_if_neq(new);
}

/// The mouse is over the 3D view, wherever it is docked, and not over a window
/// or a panel.
pub fn over_view(camera: &Camera, window: &Window, egui: &EguiWantsInput) -> bool {
    let view = camera.logical_viewport_rect();
    let at = window.cursor_position();
    let inside = at.zip(view).is_some_and(|(at, view)| view.contains(at));
    inside && camera.is_active && !egui.wants_any_pointer_input()
}

/// A left click on the floor with Ctrl (Cmd on a Mac) sends a wheeled robot or
/// drone there, and an arm's tool. A plain click only tells so, so that a
/// careless click never moves the robot. A drag turns the view instead, in
/// [`move_camera`].
#[allow(clippy::too_many_arguments)]
pub fn click_goal(
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    editor: Res<Editor>,
    mut show: ResMut<Show>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
    buttons: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    egui: Res<EguiWantsInput>,
    seen: Res<Seen>,
    mount: Res<Mount>,
    mut route: ResMut<Route>,
    mut pressed: Local<Option<Vec3>>,
    mut click: Local<Option<Vec2>>,
    mut gizmos: Gizmos,
) {
    let (camera, at) = *camera;
    // Not through the Sensors window, which may be docked in front of it.
    let over = over_view(camera, &window, &egui) && !seen.has_mouse();
    // Where the mouse points on the plane at `level`, in robot coordinates.
    let under_mouse = |level: f32| {
        let cursor = window.cursor_position()?;
        let ray = camera.viewport_to_world(at, cursor).ok()?;
        let flat = InfinitePlane3d::new(Vec3::Y);
        let hit = ray.plane_intersection_point(Vec3::Y * level, flat)?;
        Some(to_bevy().inverse() * hit)
    };
    if options.place_robot && !editor.open {
        if buttons.just_pressed(MouseButton::Left) && over {
            *pressed = under_mouse(0.0);
        } else if buttons.just_released(MouseButton::Left)
            && let Some(from) = pressed.take()
        {
            // The way it faces is where the mouse was dragged to.
            let to = under_mouse(0.0).unwrap_or(from);
            let way = to - from;
            let now = session.pose().map_or(0.0, |p| p.yaw());
            let yaw = if way.length() > 0.1 {
                f64::from(way.y.atan2(way.x))
            } else {
                now
            };
            let at = [f64::from(from.x), f64::from(from.y), yaw];
            if session.is_real() {
                session.set_pose(at);
            } else {
                // With Shift, it is not told: does it find itself?
                let secret = keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]);
                session.put(at, !secret);
            }
            options.place_robot = false;
        }
        if let Some(from) = *pressed
            && let Some(to) = under_mouse(0.0)
        {
            draw_drag(&mut gizmos, from, to);
        }
        return;
    }
    // From the toolbar's Mark spots: a click adds a spot to the route, and a
    // drag from it the way to face there. Esc ends it.
    if route.marking {
        let done = keys.just_pressed(KeyCode::Escape) || editor.open || session.is_arm();
        if done {
            route.marking = false;
            *pressed = None;
        } else if buttons.just_pressed(MouseButton::Left) && over {
            *pressed = under_mouse(0.0);
        } else if buttons.just_released(MouseButton::Left)
            && let Some(from) = pressed.take()
        {
            let way = under_mouse(0.0).map_or(Vec3::ZERO, |to| to - from);
            let turned = way.length() > 0.1;
            let heading = turned.then(|| f64::from(way.y.atan2(way.x)).to_degrees());
            let at = [f64::from(from.x), f64::from(from.y)];
            route.add_spot(at, heading, &mut session);
        }
        if let Some(from) = *pressed
            && let Some(to) = under_mouse(0.0)
        {
            draw_drag(&mut gizmos, from, to);
        }
        *click = None;
        return;
    }
    // A sensor's handle being dragged is no click on the floor.
    if editor.open || mount.busy() {
        *click = None;
        return;
    }
    // An arm's tool goes to the point under the mouse at the height it has.
    let height = match session.cfg.kind {
        RobotKind::Drone(_) => options.height,
        RobotKind::Arm(_) => options.tool[2],
        _ => 0.0,
    };
    let level = if session.is_arm() { height as f32 } else { 0.0 };
    if buttons.just_pressed(MouseButton::Left) && over {
        *click = window.cursor_position();
        *pressed = under_mouse(level);
    }
    // While it is dragged: the way it is to face.
    if keys.any_pressed(COMMAND)
        && !session.is_arm()
        && click.is_some()
        && let Some(from) = *pressed
        && let Some(to) = under_mouse(level)
    {
        draw_drag(&mut gizmos, from, to);
    }
    // Where the button is let go again.
    let Some(from) = click.take_if(|_| buttons.just_released(MouseButton::Left)) else {
        return;
    };
    let dragged = (window.cursor_position()).is_none_or(|now| now.distance(from) > DRAG);
    // From the toolbar, a plain click sends it too. A drag still turns the view.
    let send = keys.any_pressed(COMMAND) || (show.click_to_send && !dragged);
    if !send {
        // A plain drag turned the view.
        if !dragged {
            show.click_hint = Some(Instant::now());
        }
        return;
    }
    let Some(p) = pressed.take() else {
        return;
    };
    let goal = [p.x as f64, p.y as f64, height];
    if session.is_arm() {
        options.tool = goal;
    }
    // Dragged on: the way it is to face there.
    let way = under_mouse(level).map(|to| to - p);
    let goal = match way.filter(|w| dragged && w.length() > 0.1 && !session.is_arm()) {
        Some(w) => Goal::Facing {
            at: goal,
            heading: f64::from(w.y.atan2(w.x)).to_degrees(),
        },
        None => Goal::At(goal),
    };
    if keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]) {
        session.then(goal);
    } else {
        session.go_to(goal);
    }
}

/// Ctrl, or Cmd on a Mac: with a click, it sends the robot.
pub const COMMAND: [KeyCode; 4] = [
    KeyCode::ControlLeft,
    KeyCode::ControlRight,
    KeyCode::SuperLeft,
    KeyCode::SuperRight,
];

/// Whether the 3D view shows. While another tab hides it, nothing needs to
/// be drawn in it.
pub fn shown(cameras: Query<&Camera, With<Camera3d>>) -> bool {
    cameras.iter().any(|camera| camera.is_active)
}

/// Draws the map, the costmaps and the 3D points again, but only when they
/// have changed. They can have many thousands of lines.
#[allow(clippy::too_many_arguments)]
pub fn draw_kept(
    session: Res<Session>,
    show: Res<Show>,
    seen: Res<Seen>,
    displays: Res<Displays>,
    route: Res<Route>,
    (editor, options): (Res<Editor>, Res<Options>),
    mut drawn: Local<Drawn>,
    mut kept: Query<(&Kept, &mut Gizmo)>,
    mut drawings: ResMut<Assets<GizmoAsset>>,
) {
    let grid = show.grid.then(|| session.sim().floor());
    let map = show.map.then(|| session.view.map.clone());
    let costmaps = match session.real_robot() {
        Some(real) if show.costmaps => real.costmaps.clone(),
        _ => [None, None],
    };
    let points = seen.changed().filter(|_| !seen.hide_points);
    let mut changed = Vec::new();
    if drawn.grid != grid {
        drawn.grid = grid;
        changed.push(Kept::Grid);
    }
    if !same(&drawn.map, &map) {
        drawn.map = map;
        changed.push(Kept::Map);
    }
    if !(0..2).all(|i| same(&drawn.costmaps[i], &costmaps[i])) {
        drawn.costmaps = costmaps;
        changed.push(Kept::Costmaps);
    }
    if drawn.points != points {
        drawn.points = points;
        changed.push(Kept::Points);
    }
    if drawn.clouds != displays.version {
        drawn.clouds = displays.version;
        changed.push(Kept::Clouds);
    }
    let stops = Some((route.version(), session.generation));
    if drawn.route != stops {
        drawn.route = stops;
        changed.push(Kept::Route);
    }
    // The editor shows the scene's own, as they are changed.
    let (places, zones) = match editor.scene(&options) {
        Some(scene) => (&scene.places, &scene.zones),
        None => (&session.places, &session.zones),
    };
    if drawn.places != *places || drawn.zones != *zones {
        drawn.places.clone_from(places);
        drawn.zones.clone_from(zones);
        changed.push(Kept::Marks);
    }
    for (layer, mut gizmo) in &mut kept {
        if !changed.contains(layer) {
            continue;
        }
        let mut drawing = GizmoAsset::new();
        match layer {
            Kept::Grid => {
                if let Some(floor) = drawn.grid {
                    draw_grid(&mut drawing, floor);
                }
            }
            Kept::Map => {
                if let Some(map) = &drawn.map {
                    draw_map(&mut drawing, map);
                }
            }
            Kept::Costmaps => {
                for (costmap, high) in drawn.costmaps.iter().zip([0.015, 0.03]) {
                    if let Some(costmap) = costmap {
                        draw_costmap(&mut drawing, costmap, high);
                    }
                }
            }
            Kept::Points if points.is_some() => draw_points(&mut drawing, &seen.points),
            Kept::Points => {}
            Kept::Clouds => {
                let clouds = [
                    (&displays.lidar, LIDAR_COLOUR),
                    (&displays.depth, DEPTH_COLOUR),
                ];
                for (cloud, one) in clouds.into_iter().filter(|c| c.0.show) {
                    draw_cloud(&mut drawing, cloud.points(one), cloud.size);
                }
            }
            Kept::Route => draw_route(&mut drawing, &route.plan, &session.places),
            Kept::Marks => draw_marks(&mut drawing, &drawn.places, &drawn.zones),
        }
        gizmo.handle = drawings.add(drawing);
    }
}

/// Whether both are the very same data, or both are missing.
fn same<T>(a: &Option<Arc<T>>, b: &Option<Arc<T>>) -> bool {
    match (a, b) {
        (Some(a), Some(b)) => Arc::ptr_eq(a, b),
        (a, b) => a.is_none() && b.is_none(),
    }
}

/// How high a spot's post is, at least, in metres, and where its name shows.
const POST: f64 = 0.4;

/// The route: its spots as rings with a post and the way to face there, and
/// lines from stop to stop in order. Places have their flags already.
fn draw_route(drawing: &mut GizmoAsset, plan: &RoutePlan, places: &[Place]) {
    let color = Color::srgb(1.0, 0.77, 0.24);
    let flat = Quat::from_rotation_x(FRAC_PI_2);
    let floor = |x: f64, y: f64| point([x, y, 0.0]) + Vec3::Y * 0.04;
    let mut last = None;
    for mark in plan.marks(places) {
        let [x, y, z] = mark.at;
        let at = floor(x, y);
        if let Some(before) = last {
            drawing.line(before, at, color);
        }
        last = Some(at);
        if mark.spot.is_none() {
            continue;
        }
        drawing.circle(Isometry3d::new(at, flat), 0.18, color);
        drawing.line(at, point([x, y, z.max(POST)]), color);
        if let Some(heading) = mark.heading {
            let (sin, cos) = heading.to_radians().sin_cos();
            let to = floor(x + cos * 0.5, y + sin * 0.5);
            drawing.arrow(at, to, color).with_tip_length(0.15);
        }
    }
}

/// Faint lines every metre on the floor, to judge distances by.
fn draw_grid(drawing: &mut GizmoAsset, [x, y]: [f32; 2]) {
    let color = Color::srgba(1.0, 1.0, 1.0, 0.08);
    let at = |x: f32, y: f32| to_bevy() * Vec3::new(x, y, 0.003);
    let (half_x, half_y) = (x / 2.0, y / 2.0);
    for i in -(half_x as i32)..=half_x as i32 {
        let x = i as f32;
        drawing.line(at(x, -half_y), at(x, half_y), color);
    }
    for i in -(half_y as i32)..=half_y as i32 {
        let y = i as f32;
        drawing.line(at(-half_x, y), at(half_x, y), color);
    }
}

/// The occupied cells of the map, as short purple posts.
fn draw_map(drawing: &mut GizmoAsset, map: &[[f64; 2]]) {
    let color = Color::srgb(0.75, 0.45, 1.0);
    for &[x, y] in map {
        drawing.line(point([x, y, 0.01]), point([x, y, 0.12]), color);
    }
}

/// Measured points in the world, coloured by height.
fn draw_points(drawing: &mut GizmoAsset, points: &[[f32; 3]]) {
    let every = points.len().div_ceil(MOST_POINTS).max(1);
    for p in points.iter().step_by(every) {
        let [r, g, b] = tint(p[2]);
        let at = to_bevy() * Vec3::from(*p);
        drawing.line(at, at + Vec3::Y * 0.025, Color::srgb(r, g, b));
    }
}

/// Points of a cloud as small crosses, so that they show from every side.
fn draw_cloud(
    drawing: &mut GizmoAsset,
    points: impl Iterator<Item = ([f32; 3], [f32; 3])>,
    size: f32,
) {
    let half = size / 2.0;
    for (p, [r, g, b]) in points {
        let at = to_bevy() * Vec3::from(p);
        let color = Color::srgb(r, g, b);
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            drawing.line(at - axis * half, at + axis * half, color);
        }
    }
}

/// Laser points, path, goals and the robot's axes. They are few, so they are
/// drawn every frame.
pub fn draw_overlays(session: Res<Session>, show: Res<Show>, mut gizmos: Gizmos) {
    let lidar = session.cfg.lidar().map(|l| l.position);
    if show.laser
        && let (Some(scan), Some(pose), Some(lidar)) = (&session.scan, session.pose(), lidar)
    {
        let rot = Quat::from_array(pose.orientation.map(|v| v as f32));
        let base = Vec3::from(pose.position.map(|v| v as f32));
        // A real robot's tf knows best where its scanner is.
        let (mount, turn) = match session.frame(&scan.header.frame_id) {
            Some((at, turn)) => (at, Quat::from_array(turn.map(|v| v as f32))),
            None => (lidar, Quat::IDENTITY),
        };
        let mount = Vec3::from(mount.map(|v| v as f32));
        let place = |p: Vec3| to_bevy() * (base + rot * (mount + turn * p));
        let color = Color::srgb(1.0, 0.25, 0.25);
        for [x, y] in scan.hits() {
            let p = Vec3::new(x as f32, y as f32, 0.0);
            gizmos.line(place(p - Vec3::Z * 0.04), place(p + Vec3::Z * 0.04), color);
        }
    }
    if show.costmaps
        && let Some(real) = session.real_robot()
    {
        let plan = real.plan.iter().map(|p| point([p[0], p[1], 0.05]));
        gizmos.linestrip(plan, Color::srgb(1.0, 0.6, 0.1));
    }
    if show.frames {
        draw_frames(&session, &mut gizmos);
    }
    if show.path {
        let path = (session.view.path.iter()).map(|p| point(*p) + Vec3::Y * 0.02);
        gizmos.linestrip(path, Color::srgb(0.2, 0.95, 0.5));
    }
    // A goal for an arm's tool, also of an arm that a robot carries, which
    // is above the floor.
    let carries = session.cfg.carried_arm().is_some();
    let tool = |goal: &Pose| session.is_arm() || (carries && goal.position[2] > 0.01);
    for goal in session.later() {
        let color = Color::srgb(0.5, 0.8, 0.6);
        let at = Isometry3d::new(
            point(goal.position) + Vec3::Y * 0.02,
            Quat::from_rotation_x(FRAC_PI_2),
        );
        gizmos.circle(at, 0.2, color);
        if goal.has_orientation() && !tool(&goal) {
            draw_heading(&mut gizmos, &goal, color);
        }
    }
    if let Some(goal) = session.goal {
        let color = Color::srgb(0.2, 0.95, 0.5);
        let arm = tool(&goal);
        if goal.has_orientation() && !arm {
            draw_heading(&mut gizmos, &goal, color);
        }
        let goal = goal.position;
        let at = point(goal) + Vec3::Y * 0.02;
        if arm {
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
        let pose = session.true_pose();
        (
            pose.position,
            Quat::from_array(pose.orientation.map(|v| v as f32)),
        )
    };
    // Robot axes: x red, y green, z blue.
    for (axis, color) in AXES {
        let size = if session.is_arm() { 0.2 } else { 0.5 };
        gizmos.line(point(p), point(p) + to_bevy() * (q * axis) * size, color);
    }
}

/// How high a place's flag is, at least, in metres.
const FLAG: f64 = 0.6;

/// Places as a flag with a ring, and an arrow the way to face there. Zones as
/// a frame on the floor, crossed out and red for those to keep out of.
fn draw_marks(drawing: &mut GizmoAsset, places: &[Place], zones: &[Zone]) {
    let blue = Color::srgb(0.35, 0.65, 1.0);
    let floor = |x: f64, y: f64| point([x, y, 0.0]) + Vec3::Y * 0.02;
    let flat = Quat::from_rotation_x(FRAC_PI_2);
    for place in places {
        let [x, y, z] = place.at.map(f64::from);
        drawing.circle(Isometry3d::new(floor(x, y), flat), 0.25, blue);
        let top = point([x, y, z.max(FLAG)]);
        drawing.line(floor(x, y), top, blue);
        let flag = top + Vec3::new(0.2, -0.08, 0.0);
        drawing.linestrip([top, flag, top - Vec3::Y * 0.16], blue);
        if let Some(heading) = place.heading {
            let (sin, cos) = f64::from(heading).to_radians().sin_cos();
            let to = [x + cos * 0.5, y + sin * 0.5, 0.0];
            let (from, to, tip) = arrow_ends([x, y, 0.0], to);
            drawing.arrow(from, to, blue).with_tip_length(tip);
        }
    }
    for zone in zones {
        let color = if zone.keep_out {
            Color::srgb(1.0, 0.3, 0.25)
        } else {
            Color::srgb(0.95, 0.75, 0.2)
        };
        let [x, y] = zone.at.map(f64::from);
        let frame = Isometry3d::new(floor(x, y), flat);
        drawing.rect(frame, Vec2::from(zone.size), color);
        if zone.keep_out {
            let [l, w] = zone.size.map(|s| f64::from(s) / 2.0);
            let corner = |a: f64, b: f64| floor(x + a * l, y + b * w);
            drawing.line(corner(-1.0, -1.0), corner(1.0, 1.0), color);
            drawing.line(corner(-1.0, 1.0), corner(1.0, -1.0), color);
        }
    }
}

/// The names of the places and zones, beside them in the 3D view.
pub fn name_marks(
    mut contexts: EguiContexts,
    session: Res<Session>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
    route: Res<Route>,
) -> Result {
    let marks = session.places.len() + session.zones.len() + route.labels().len();
    if marks == 0 {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let (camera, at) = *camera;
    // While another tab hides the view, it draws nothing.
    if !camera.is_active {
        return Ok(());
    }
    let Some(shown) = camera.logical_viewport_rect() else {
        return Ok(());
    };
    // From the window's pixels to egui's points.
    let scale = window.scale_factor() / ctx.pixels_per_point();
    let flag = |p: &Place| [p.at[0], p.at[1], p.at[2].max(FLAG as f32)];
    let places = (session.places.iter()).map(|p| (&p.name, flag(p)));
    let zones = (session.zones.iter()).map(|z| (&z.name, [z.at[0], z.at[1], 0.0]));
    let post = POST as f32;
    let spots = (route.labels().iter()).map(|(n, [x, y, z])| (n, [*x, *y, z.max(post)]));
    let painter = ctx.layer_painter(egui::LayerId::background());
    let font = egui::FontId::proportional(13.0);
    for (name, [x, y, z]) in places.chain(zones).chain(spots) {
        let spot = to_bevy() * Vec3::new(x, y, z + 0.1);
        let Ok(spot) = camera.world_to_viewport(at, spot) else {
            continue;
        };
        if !shown.contains(spot) {
            continue;
        }
        let spot = egui::pos2(spot.x * scale, spot.y * scale);
        let below = spot + egui::vec2(1.0, 1.0);
        let (shadow, white) = (egui::Color32::BLACK, egui::Color32::WHITE);
        let bottom = egui::Align2::CENTER_BOTTOM;
        painter.text(below, bottom, name, font.clone(), shadow);
        painter.text(spot, bottom, name, font.clone(), white);
    }
    Ok(())
}

/// An arrow on the floor from where `pose` is, the way it faces, as RViz
/// shows a goal pose.
fn draw_heading(gizmos: &mut Gizmos, pose: &Pose, color: Color) {
    let [x, y, z] = pose.position;
    let (sin, cos) = pose.yaw().sin_cos();
    let to = [x + cos * 0.6, y + sin * 0.6, z];
    draw_arrow(gizmos, pose.position, to, color);
}

/// The way the robot is to face, while the mouse is dragged from `from` to
/// `to`.
fn draw_drag(gizmos: &mut Gizmos, from: Vec3, to: Vec3) {
    if to.distance(from) > 0.1 {
        let [from, to] = [from, to].map(|p| p.to_array().map(f64::from));
        draw_arrow(gizmos, from, to, Color::srgb(0.2, 0.95, 0.5));
    }
}

/// An arrow just above the floor, from `from` to `to`.
fn draw_arrow(gizmos: &mut Gizmos, from: [f64; 3], to: [f64; 3], color: Color) {
    let (from, to, tip) = arrow_ends(from, to);
    gizmos.arrow(from, to, color).with_tip_length(tip);
}

/// Where an arrow just above the floor starts and ends, and how long its tip is.
fn arrow_ends(from: [f64; 3], to: [f64; 3]) -> (Vec3, Vec3, f32) {
    let lift = Vec3::Y * 0.03;
    let (from, to) = (point(from) + lift, point(to) + lift);
    (from, to, (to.distance(from) * 0.3).min(0.2))
}

/// The cells of a costmap that cost something, as flat strokes at `high`.
fn draw_costmap(drawing: &mut GizmoAsset, costmap: &Costmap, high: f32) {
    let half = costmap.size as f32 / 2.0;
    for &([x, y], cost) in &costmap.cells {
        let at = Vec3::new(x as f32, y as f32, high);
        let (from, to) = (at - Vec3::X * half, at + Vec3::X * half);
        drawing.line(to_bevy() * from, to_bevy() * to, cost_color(cost));
    }
}

/// RViz's colours for costs: purple where the robot would touch something,
/// cyan where its middle must not go, and red to blue for less.
fn cost_color(cost: i8) -> Color {
    match cost {
        100.. => Color::srgb(0.6, 0.1, 0.8),
        99 => Color::srgb(0.1, 0.8, 0.9),
        _ => {
            let c = f32::from(cost) / 98.0;
            Color::srgba(c, 0.1, 1.0 - c, 0.8)
        }
    }
}

/// The real robot's frames from its tf, each as three short axes.
fn draw_frames(session: &Session, gizmos: &mut Gizmos) {
    let (Some(real), Some(pose)) = (session.real_robot(), session.pose()) else {
        return;
    };
    let Some(frames) = &real.frames else {
        return;
    };
    let odom = session.odom.as_ref();
    let base = frames.base(odom.map_or("", |o| o.child_frame_id.as_str()));
    let rot = Quat::from_array(pose.orientation.map(|v| v as f32));
    let at = Vec3::from(pose.position.map(|v| v as f32));
    for (_, _, place) in frames.below(base) {
        let t = place.translation.vector;
        let r = place.rotation;
        let origin = at + rot * Vec3::new(t.x as f32, t.y as f32, t.z as f32);
        let turn = rot * Quat::from_xyzw(r.i as f32, r.j as f32, r.k as f32, r.w as f32);
        for (axis, color) in AXES {
            let end = origin + turn * axis * 0.1;
            gizmos.line(to_bevy() * origin, to_bevy() * end, color);
        }
    }
}
