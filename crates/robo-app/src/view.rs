//! The 3D view. Robots use z up and Bevy uses y up, so everything hangs under
//! one root that is turned by 90 degrees.

use crate::displays::{DEPTH_COLOUR, Displays, LIDAR_COLOUR};
use crate::editor::Editor;
use crate::library::Graphics;
use crate::lighter::Parts;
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
use bevy::light::{CascadeShadowConfig, CascadeShadowConfigBuilder, NotShadowCaster};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use bevy::render::render_resource::BlendState;
use bevy::window::PrimaryWindow;
use bevy_egui::{EguiContexts, PrimaryEguiContext, egui, input::EguiWantsInput};
use robo_link::Costmap;
use robo_msgs::{Pose, RobotKind};
use robo_sim::scene::{Place, Zone, daylight, sun_direction};
use robo_sim::suite::Goal;
use robo_sim::{Simulation, Visual};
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

/// How often a growing map is drawn again in the 3D view, at most.
const MAP_REDRAW: Duration = Duration::from_millis(500);

/// With light graphics, larger meshes are drawn with fewer triangles.
pub(crate) const MOST_TRIANGLES: usize = 4_000;

fn point(p: [f64; 3]) -> Vec3 {
    to_bevy() * Vec3::from(p.map(|v| v as f32))
}

#[derive(Component)]
pub struct Root;

/// One of the simulation's shapes, drawn alone. Those that never move may
/// be joined into one mesh instead.
#[derive(Component)]
pub struct Shape;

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
    /// When the map was drawn, and the robot, by its number, whose it is.
    map_at: Option<Instant>,
    map_of: usize,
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
    /// The scene's own shapes.
    scenery: Scenery,
    /// The robots' shapes, in the order of `Simulation::visuals`, and the
    /// triangles drawn of them and in their models.
    robots: Vec<Entity>,
    robots_drawn: (usize, usize),
    /// The robots that the shapes were built for, how often things had
    /// moved then, and the simulated time.
    then: (usize, u64, f64),
    /// Kept between builds, so that a mesh is made once.
    forms: Forms,
    paints_of: HashMap<[u32; 3], Handle<StandardMaterial>>,
    /// The floor that the shadows were fitted to.
    floor: Option<[f32; 2]>,
    /// Faint marks where the scene's gases and sounds are, and whether they
    /// show: with Sensor coverage.
    sources: Vec<Entity>,
    sources_shown: bool,
}

/// A faint mark where a gas of the scene comes out, or a sound is.
#[derive(Component)]
pub struct SourceMark;

/// How far a gas or sound's mark reaches around it, in metres.
const SOURCE_MARK: f32 = 0.12;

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

/// How bright the sun and the light from the other side are by day.
const SUN: f32 = 9_000.0;
const FILL: f32 = 2_500.0;
/// How bright a scene's lamp is with power 1, in lumens.
const LAMP: f32 = 200_000.0;

/// A lamp of the scene, which a `[[light]]` with `at` puts there.
#[derive(Component)]
pub struct SceneLamp;

/// The scene's sun at its time of day, and its lamps. Set only when another
/// simulation was loaded: they do not move.
pub fn scene_lights(
    mut commands: Commands,
    session: Res<Session>,
    mut made: Local<Option<u32>>,
    sun: Single<(&mut DirectionalLight, &mut Transform), With<Sun>>,
    mut fill: Query<&mut DirectionalLight, Without<Sun>>,
    lamps: Query<Entity, With<SceneLamp>>,
) {
    if *made == Some(session.generation) {
        return;
    }
    *made = Some(session.generation);
    for lamp in &lamps {
        commands.entity(lamp).despawn();
    }
    let lights = session.sim().scene_lights();
    let hours = lights.iter().find_map(|l| l.sun);
    let (mut light, mut placed) = sun.into_inner();
    let (share, colour, way) = match hours {
        Some(hours) => {
            let share = daylight(hours);
            // By night, the moon's light is bluish.
            let colour = match share < 0.2 {
                true => Color::srgb(0.7, 0.75, 1.0),
                false => Color::WHITE,
            };
            let way = to_bevy() * Vec3::from_array(sun_direction(hours));
            (share, colour, way * 15.0)
        }
        None => (1.0, Color::WHITE, Vec3::new(6.0, 14.0, 5.0)),
    };
    light.illuminance = SUN * share;
    light.color = colour;
    *placed = Transform::from_translation(way).looking_at(Vec3::ZERO, Vec3::Y);
    for mut other in &mut fill {
        other.illuminance = FILL * share;
    }
    // As bright as the scene's `[randomize]` light makes the cameras see it.
    let bright = session.sim().randomized_light();
    for lamp in lights {
        let Some(at) = lamp.at else {
            continue;
        };
        let [r, g, b] = lamp.color.unwrap_or([1.0; 3]);
        let point = PointLight {
            color: Color::srgb(r, g, b),
            intensity: LAMP * lamp.power * bright,
            range: lamp.range,
            shadow_maps_enabled: false,
            ..default()
        };
        let place = Transform::from_translation(to_bevy() * Vec3::from_array(at));
        commands.spawn((SceneLamp, point, place));
    }
}

/// The surface of the scene's water.
#[derive(Component)]
pub struct WaterSurface;

/// Draws the scene's water, see-through, when another scene was loaded.
pub fn scene_water(
    mut commands: Commands,
    session: Res<Session>,
    mut made: Local<Option<u32>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    old: Query<Entity, With<WaterSurface>>,
) {
    if *made == Some(session.generation) {
        return;
    }
    *made = Some(session.generation);
    for surface in &old {
        commands.entity(surface).despawn();
    }
    let Some(water) = session.sim().water() else {
        return;
    };
    let [x, y] = session.sim().floor();
    let material = StandardMaterial {
        base_color: Color::srgba(0.15, 0.4, 0.6, 0.55),
        alpha_mode: AlphaMode::Blend,
        perceptual_roughness: 0.2,
        ..default()
    };
    let at = to_bevy() * Vec3::new(0.0, 0.0, water.level);
    commands.spawn((
        WaterSurface,
        Mesh3d(meshes.add(Plane3d::default().mesh().size(x, y))),
        MeshMaterial3d(materials.add(material)),
        Transform::from_translation(at),
        NotShadowCaster,
    ));
}

/// Builds the 3D objects when another robot or scene was loaded. When only
/// robots were added, the scene's shapes stay; when the scene is the same,
/// so do they; and a mesh is made once for every form, and kept while it is
/// still used.
#[allow(clippy::too_many_arguments)] // a system, which gets what it needs
pub fn rebuild(
    mut commands: Commands,
    session: Res<Session>,
    mut shapes: ResMut<Shapes>,
    root: Single<Entity, With<Root>>,
    mut orbit: Single<&mut Orbit>,
    mut sun: Single<&mut CascadeShadowConfig, With<Sun>>,
    (mut meshes, mut materials): (ResMut<Assets<Mesh>>, ResMut<Assets<StandardMaterial>>),
    files: Res<Files>,
    show: Res<Show>,
    mut marks: Query<&mut Visibility, With<SourceMark>>,
) {
    // The gases' and sounds' marks show with Sensor coverage.
    if shapes.sources_shown != show.coverage {
        shapes.sources_shown = show.coverage;
        for mut mark in &mut marks {
            *mark = shown_if(show.coverage);
        }
    }
    let graphics = files.1.graphics;
    if shapes.generation == Some(session.generation) && shapes.graphics == Some(graphics) {
        return;
    }
    let shapes = &mut *shapes;
    let sim = session.sim();
    let light = graphics == Graphics::Light;
    let robots = sim.robots();
    let scenery = sim.robot_shapes_of(0).start;
    let poses = sim.poses();
    // The scene's shapes that move, such as people who walk and boxes that
    // can be pushed. The others stand still.
    let mut still = vec![true; scenery];
    for &k in sim.moving_visuals() {
        if let Some(s) = still.get_mut(k) {
            *s = false;
        }
    }
    let squashed: Vec<(usize, f32)> = (0..robots).filter_map(|i| sim.squash_of(i)).collect();
    let place = |k: usize| placed(poses[k], squashed.iter().find(|s| s.0 == k).map(|s| s.1));
    let quick = Quick {
        name: session.scene_name.clone(),
        light,
        shapes: scenery,
        poses: poses_print(&poses[..scenery], &still),
    };
    // Robots were added to the same simulation, and nothing else changed.
    let (before, moves, time) = shapes.then;
    let added = shapes.scenery.quick.as_ref() == Some(&quick)
        && before > 0
        && robots > before
        && sim.moves() >= moves
        && sim.time() >= time
        && sim.robot_shapes_of(before - 1).end == scenery + shapes.robots.len();
    let mut maker = Maker {
        commands: &mut commands,
        meshes: &mut meshes,
        materials: &mut materials,
        root: *root,
        light,
        forms: &mut shapes.forms,
        old: HashMap::new(),
        paints: &mut shapes.paints_of,
        triangles: 0,
        detailed: 0,
    };
    if added {
        for i in before..robots {
            for (k, v) in sim.robot_shapes_of(i).zip(sim.visuals_of(i)) {
                let print = fingerprint(&v.vertices, &v.triangles);
                shapes.robots.push(maker.shape(v, print, place(k)));
            }
        }
        shapes.robots_drawn.0 += maker.triangles;
        shapes.robots_drawn.1 += maker.detailed;
    } else {
        // Meshes that are not used again are dropped, so that memory does
        // not grow from scene to scene.
        maker.old = std::mem::take(&mut *maker.forms);
        for shape in shapes.robots.drain(..) {
            maker.commands.entity(shape).despawn();
        }
        let mut visuals = sim.visuals();
        let mut prints: Vec<_> = (visuals.iter())
            .map(|v| fingerprint(&v.vertices, &v.triangles))
            .collect();
        let own = visuals.split_off(scenery);
        let own_prints = prints.split_off(scenery);
        let print = scenery_print(&visuals, &prints, quick.poses, &still, light);
        let kept = &mut shapes.scenery;
        if kept.print != Some(print) {
            for shape in kept.entities.drain(..) {
                maker.commands.entity(shape).despawn();
            }
            kept.moving.clear();
            // With light graphics, the shapes that never move are joined
            // into one mesh for each paint: few meshes draw faster.
            let mut fixed = Vec::new();
            for (k, (v, print)) in visuals.into_iter().zip(prints).enumerate() {
                if light && still[k] {
                    fixed.push((v, poses[k]));
                    continue;
                }
                let shape = maker.shape(v, print, place(k));
                kept.entities.push(shape);
                if !still[k] {
                    kept.moving.push((k, shape));
                }
            }
            let joined = maker.joined(fixed);
            kept.joined = joined.len();
            kept.entities.extend(joined);
            kept.drawn = (maker.triangles, maker.detailed);
            kept.print = Some(print);
            (maker.triangles, maker.detailed) = (0, 0);
        } else {
            // The scene's shapes are kept, and so are their meshes.
            for print in prints {
                if let Some(made) = maker.old.remove(&(print, light)) {
                    maker.forms.insert((print, light), made);
                }
            }
        }
        for (k, (v, print)) in (scenery..).zip(own.into_iter().zip(own_prints)) {
            shapes.robots.push(maker.shape(v, print, place(k)));
        }
        shapes.robots_drawn = (maker.triangles, maker.detailed);
        for mark in shapes.sources.drain(..) {
            maker.commands.entity(mark).despawn();
        }
        shapes.sources = source_marks(&mut maker, sim, shapes.sources_shown);
    }
    shapes.scenery.quick = Some(quick);
    shapes.then = (robots, sim.moves(), sim.time());
    shapes.count = poses.len();
    shapes.triangles = shapes.scenery.drawn.0 + shapes.robots_drawn.0;
    shapes.detailed = shapes.scenery.drawn.1 + shapes.robots_drawn.1;
    shapes.meshes = shapes.forms.len() + shapes.scenery.joined;
    shapes.paints = shapes.paints_of.len();

    // The shadows reach over the whole floor, as far as they can stay sharp.
    let floor = sim.floor();
    if shapes.floor != Some(floor) {
        shapes.floor = Some(floor);
        let across = Vec2::from(floor).length();
        **sun = CascadeShadowConfigBuilder {
            num_cascades: 1,
            maximum_distance: across.clamp(SHADOWS, MOST_SHADOWS),
            ..default()
        }
        .build();
    }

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

/// Shown when `on`, else hidden.
fn shown_if(on: bool) -> Visibility {
    if on {
        Visibility::Inherited
    } else {
        Visibility::Hidden
    }
}

/// A faint mark where each of the scene's gases comes out, green, and where
/// each of its sounds is, orange: made once for each scene, and shown with
/// Sensor coverage.
fn source_marks(maker: &mut Maker<'_, '_, '_>, sim: &Simulation, shown: bool) -> Vec<Entity> {
    let (gases, sounds) = (sim.gas_sources(), sim.sound_sources());
    if gases.is_empty() && sounds.is_empty() {
        return Vec::new();
    }
    let ball = maker.meshes.add(Sphere::new(SOURCE_MARK));
    let faint = |[r, g, b]: [f32; 3]| StandardMaterial {
        base_color: Color::srgba(r, g, b, 0.35),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        ..default()
    };
    let gas = maker.materials.add(faint([0.3, 0.9, 0.4]));
    let sound = maker.materials.add(faint([1.0, 0.6, 0.2]));
    let gas_at = gases.iter().map(|g| (g.at, &gas));
    let sound_at = sounds.iter().map(|s| (s.at, &sound));
    gas_at
        .chain(sound_at)
        .map(|(at, paint)| {
            let mark = (
                SourceMark,
                Mesh3d(ball.clone()),
                MeshMaterial3d(paint.clone()),
                Transform::from_translation(Vec3::from(at)),
                shown_if(shown),
                NotShadowCaster,
            );
            let mark = maker.commands.spawn(mark).id();
            maker.commands.entity(maker.root).add_child(mark);
            mark
        })
        .collect()
}

/// How far shadows reach at least, and at most, in metres.
const SHADOWS: f32 = 60.0;
const MOST_SHADOWS: f32 = 400.0;

/// Parts smaller than this, in metres, cast no shadow: it could hardly be
/// seen, and costs as much as a large one's.
const SMALL: f32 = 0.05;

/// The fingerprint of a mesh, as [`fingerprint`] gives it.
type Print = (u64, usize, usize);

/// A pose as `Simulation::poses` gives it: position, and rotation as x, y,
/// z, w.
type Placed = ([f32; 3], [f32; 4]);

/// The same scene of the same simulation, as far as can be told without
/// making its shapes: for when only robots were added.
#[derive(PartialEq)]
struct Quick {
    name: String,
    light: bool,
    /// How many shapes the scene has, and where those that stand still are.
    shapes: usize,
    poses: u64,
}

/// The scene's own shapes, kept while only the robots change.
#[derive(Default)]
struct Scenery {
    /// What they are: see [`scenery_print`].
    print: Option<u64>,
    quick: Option<Quick>,
    /// Their objects, those that were joined too.
    entities: Vec<Entity>,
    /// Those that move, by their number in `Simulation::visuals`.
    moving: Vec<(usize, Entity)>,
    /// How many meshes were joined from shapes that stand still.
    joined: usize,
    /// Triangles drawn, and in the models.
    drawn: (usize, usize),
}

/// The meshes of every form, and how many triangles each has. By the form's
/// fingerprint, and whether it was made lighter.
type Forms = HashMap<(Print, bool), (Handle<Mesh>, usize)>;

/// Makes the 3D objects of shapes, which share their meshes and paints.
struct Maker<'a, 'w, 's> {
    commands: &'a mut Commands<'w, 's>,
    meshes: &'a mut Assets<Mesh>,
    materials: &'a mut Assets<StandardMaterial>,
    root: Entity,
    light: bool,
    forms: &'a mut Forms,
    /// Those of before: the ones still used are taken from them.
    old: Forms,
    paints: &'a mut HashMap<[u32; 3], Handle<StandardMaterial>>,
    /// Triangles drawn, and in the models, of what was made.
    triangles: usize,
    detailed: usize,
}

impl Maker<'_, '_, '_> {
    /// The paint of a colour, made once.
    fn paint(&mut self, [r, g, b]: [f32; 3]) -> Handle<StandardMaterial> {
        let materials = &mut *self.materials;
        let paint = self.paints.entry([r, g, b].map(f32::to_bits));
        let paint = paint.or_insert_with(|| {
            materials.add(StandardMaterial {
                base_color: Color::srgb(r, g, b),
                perceptual_roughness: 0.75,
                ..default()
            })
        });
        paint.clone()
    }

    /// The corners and triangles of `v`, fewer with light graphics.
    fn lighter(&self, v: Visual) -> Parts {
        if self.light {
            crate::lighter::simplify(v.vertices, v.triangles, MOST_TRIANGLES)
        } else {
            (v.vertices, v.triangles)
        }
    }

    /// The mesh of `v`, whose fingerprint is `print`, made once for all
    /// shapes of its form, and how many triangles it has.
    fn form(&mut self, v: Visual, print: Print) -> (Handle<Mesh>, usize) {
        let key = (print, self.light);
        if let Some(made) = self.forms.get(&key) {
            return made.clone();
        }
        let made = match self.old.remove(&key) {
            Some(made) => made,
            None => {
                let (vertices, triangles) = self.lighter(v);
                let count = triangles.len();
                (self.meshes.add(mesh(vertices, triangles)), count)
            }
        };
        self.forms.insert(key, made.clone());
        made
    }

    /// One shape, at `at`.
    fn shape(&mut self, v: Visual, print: Print, at: Transform) -> Entity {
        self.detailed += v.triangles.len();
        let small = is_small(&v.vertices);
        let paint = self.paint(v.color);
        let (form, triangles) = self.form(v, print);
        self.triangles += triangles;
        let shape = (Shape, Mesh3d(form), MeshMaterial3d(paint), at);
        let shape = self.commands.spawn(shape).id();
        if small {
            self.commands.entity(shape).insert(NotShadowCaster);
        }
        self.commands.entity(self.root).add_child(shape);
        shape
    }

    /// Shapes that never move, where they stand, joined into one mesh for
    /// each paint.
    fn joined(&mut self, fixed: Vec<(Visual, Placed)>) -> Vec<Entity> {
        let mut by_paint: HashMap<[u32; 3], ([f32; 3], Parts)> = HashMap::new();
        for (v, (p, q)) in fixed {
            self.detailed += v.triangles.len();
            let color = v.color;
            let (vertices, triangles) = self.lighter(v);
            let key = color.map(f32::to_bits);
            let empty = || (color, (Vec::new(), Vec::new()));
            let (_, (all, joined)) = by_paint.entry(key).or_insert_with(empty);
            let first = all.len() as u32;
            let (turn, at) = (Quat::from_array(q), Vec3::from(p));
            all.extend(
                vertices
                    .into_iter()
                    .map(|c| (turn * Vec3::from(c) + at).to_array()),
            );
            joined.extend(triangles.into_iter().map(|t| t.map(|i| i + first)));
        }
        let mut made = Vec::with_capacity(by_paint.len());
        for (color, (vertices, triangles)) in by_paint.into_values() {
            self.triangles += triangles.len();
            let paint = self.paint(color);
            let form = Mesh3d(self.meshes.add(mesh(vertices, triangles)));
            let shape = self
                .commands
                .spawn((form, MeshMaterial3d(paint), Transform::default()));
            let shape = shape.id();
            self.commands.entity(self.root).add_child(shape);
            made.push(shape);
        }
        made
    }
}

/// Where a shape is drawn at `pose`. A sitting robot's box is lower: by
/// `height`, the share of its height that it has, if given.
fn placed((p, q): Placed, height: Option<f32>) -> Transform {
    let mut at = Transform::from_translation(p.into()).with_rotation(Quat::from_array(q));
    if let Some(share) = height {
        at.scale.z = share;
    }
    at
}

/// Whether a part is so small that its shadow could hardly be seen.
fn is_small(vertices: &[[f32; 3]]) -> bool {
    let (mut low, mut high) = (Vec3::MAX, Vec3::MIN);
    for &v in vertices {
        low = low.min(v.into());
        high = high.max(v.into());
    }
    (high - low).max_element() < SMALL
}

/// Where the shapes that stand still are, to tell whether they moved.
fn poses_print(poses: &[Placed], still: &[bool]) -> u64 {
    let mut hasher = DefaultHasher::new();
    for ((p, q), _) in poses.iter().zip(still).filter(|(_, s)| **s) {
        p.map(f32::to_bits).hash(&mut hasher);
        q.map(f32::to_bits).hash(&mut hasher);
    }
    hasher.finish()
}

/// What the scene's shapes are: their forms and paints, which of them move,
/// where the others stand (`poses`, from [`poses_print`]), and how they are
/// drawn.
fn scenery_print(
    visuals: &[Visual],
    prints: &[Print],
    poses: u64,
    still: &[bool],
    light: bool,
) -> u64 {
    let mut hasher = DefaultHasher::new();
    (poses, light, still).hash(&mut hasher);
    for (v, print) in visuals.iter().zip(prints) {
        print.hash(&mut hasher);
        v.color.map(f32::to_bits).hash(&mut hasher);
    }
    hasher.finish()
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

/// The same for meshes with the same corners and triangles.
fn fingerprint(vertices: &[[f32; 3]], triangles: &[[u32; 3]]) -> Print {
    let mut hasher = DefaultHasher::new();
    for v in vertices {
        v.map(f32::to_bits).hash(&mut hasher);
    }
    triangles.hash(&mut hasher);
    (hasher.finish(), vertices.len(), triangles.len())
}

/// Triangles with flat shading, which suits technical shapes. Flat shading
/// needs a vertex of its own for each way that a corner's triangles face:
/// triangles in one plane share theirs, when that takes less memory than a
/// vertex for every corner of every triangle.
pub(crate) fn mesh(vertices: Vec<[f32; 3]>, triangles: Vec<[u32; 3]>) -> Mesh {
    let mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    );
    let Some(last) = vertices.len().checked_sub(1) else {
        return mesh.with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, Vec::<[f32; 3]>::new());
    };
    let corner = |i: u32| Vec3::from(vertices[(i as usize).min(last)]);
    let faces: Vec<Vec3> = (triangles.iter())
        .map(|t| {
            let [a, b, c] = t.map(corner);
            (b - a).cross(c - a).normalize_or_zero()
        })
        .collect();
    // The first vertex made of each corner; for each vertex made, its
    // corner, the way it faces, and the next one made of the same corner.
    let mut first = vec![u32::MAX; vertices.len()];
    let mut made: Vec<(u32, [i32; 3], u32)> = Vec::with_capacity(vertices.len());
    let mut normals = Vec::with_capacity(vertices.len());
    let mut indices = Vec::with_capacity(triangles.len() * 3);
    for (t, face) in triangles.iter().zip(&faces) {
        let way = (*face * 4096.0).round().as_ivec3().to_array();
        for &i in t {
            let i = (i as usize).min(last);
            let mut at = first[i];
            while at != u32::MAX && made[at as usize].1 != way {
                at = made[at as usize].2;
            }
            if at == u32::MAX {
                at = made.len() as u32;
                made.push((i as u32, way, first[i]));
                normals.push(face.to_array());
                first[i] = at;
            }
            indices.push(at);
        }
    }
    // A vertex with its normal takes as much memory as six indexes.
    if made.len() * 6 + indices.len() < indices.len() * 6 {
        let positions: Vec<[f32; 3]> = made.iter().map(|m| corner(m.0).to_array()).collect();
        let mesh = mesh.with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions);
        let mesh = mesh.with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
        return mesh.with_inserted_indices(Indices::U32(indices));
    }
    drop((made, normals, indices, first));
    let positions: Vec<[f32; 3]> = (triangles.iter().flatten())
        .map(|&i| corner(i).to_array())
        .collect();
    let normals: Vec<[f32; 3]> = faces.iter().flat_map(|f| [f.to_array(); 3]).collect();
    let mesh = mesh.with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
}

/// Moves the shapes that move to where they are now: the robots' and the
/// scene's that are not fixed. Those that stand still are never touched.
pub fn move_shapes(
    session: Res<Session>,
    shapes: Res<Shapes>,
    mut query: Query<&mut Transform, With<Shape>>,
    mut placed_at: Local<Option<(u32, u64)>>,
) {
    if shapes.generation != Some(session.generation) {
        return;
    }
    let sim = session.sim();
    // Nothing moved since the shapes were placed, and they were not made
    // again. A real robot's twin counts a move whenever it follows the robot.
    let now = (session.generation, sim.moves());
    if *placed_at == Some(now) && !shapes.is_changed() {
        return;
    }
    let robots = sim.robots();
    let scenery = sim.robot_shapes_of(0).start;
    // Made for other shapes than there are now.
    let Some(last) = robots.checked_sub(1) else {
        return;
    };
    if sim.robot_shapes_of(last).end != shapes.count {
        return;
    }
    *placed_at = Some(now);
    // Things that stand still cost nothing to draw again.
    let mut put = |shape: Entity, at: Transform| {
        if let Ok(mut was) = query.get_mut(shape) {
            was.set_if_neq(at);
        }
    };
    for &(k, shape) in &shapes.scenery.moving {
        put(shape, placed(pose_of(sim, k), None));
    }
    for i in 0..robots {
        let range = sim.robot_shapes_of(i);
        let own = shapes
            .robots
            .get(range.start - scenery..range.end - scenery);
        // A sitting robot's box is lower.
        let squash = sim.squash_of(i);
        let poses = range.zip(sim.poses_of(i));
        for ((k, pose), &shape) in poses.zip(own.unwrap_or_default()) {
            let height = squash.filter(|s| s.0 == k).map(|s| s.1);
            put(shape, placed(pose, height));
        }
    }
}

/// Where the `k`th of the simulation's visuals is now, as `poses` gives it.
fn pose_of(sim: &Simulation, k: usize) -> Placed {
    sim.pose_of_visual(k)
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

/// The drag with the left button that zooms the view.
pub const ZOOM_DRAG: &str = ctrl!("left drag");

/// Right button turns, middle button moves, wheel zooms. A drag with the left
/// button turns too, moves with Shift and zooms with Ctrl (Cmd on a Mac):
/// easier on a touchpad. While Click to send is on, the left button is for
/// the goals, in [`click_goal`]. A click without a drag is left to
/// [`click_goal`]; a double-click shows the whole scene again, as at the
/// start. How fast, and which way, is set in File > Settings > Camera.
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
    (mount, route, files): (Res<Mount>, Res<Route>, Res<Files>),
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
    let sending = left_for_goals(show.click_to_send, session.is_real(), route.marking);
    let free = !editor.open && !options.place_robot && !sending && !busy;
    // A click without a drag, as the button comes up: two of them close
    // together, at about the same place, show the whole scene again.
    // Not while a click sends the robot, or adds a spot, from the toolbar:
    // two quick goals.
    let click = buttons.just_released(MouseButton::Left) && over && !sending;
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
    } else if buttons.just_pressed(MouseButton::Left) && over {
        *pressed = window.cursor_position().map(|p| (p, false));
    }
    if let Some((from, dragged)) = &mut *pressed
        && let Some(now) = window.cursor_position()
    {
        *dragged |= now.distance(*from) > DRAG;
    }
    if over && !busy {
        let dragged = matches!(*pressed, Some((_, true)));
        let shift = keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]);
        let command = keys.any_pressed(COMMAND);
        let zooms = dragged && command;
        let left = dragged && !command;
        // As chosen in the settings.
        let chosen = &files.1;
        let speed = |factor: f32| factor.clamp(0.25, 3.0);
        if buttons.pressed(MouseButton::Right) || (left && !shift) {
            let turn = 0.006 * speed(chosen.turn_speed);
            let tilt = if chosen.invert_drag { -turn } else { turn };
            orbit.yaw -= motion.delta.x * turn;
            orbit.pitch = (orbit.pitch + motion.delta.y * tilt).clamp(0.05, FRAC_PI_2 - 0.01);
        }
        if buttons.pressed(MouseButton::Middle) || (left && shift) {
            let pan = 0.0012 * speed(chosen.move_speed);
            let shift = Vec3::new(-motion.delta.x, 0.0, -motion.delta.y) * orbit.distance * pan;
            let turn = Quat::from_rotation_y(orbit.yaw);
            orbit.target += turn * shift;
        }
        let lines = match scroll.unit {
            MouseScrollUnit::Line => scroll.delta.y,
            MouseScrollUnit::Pixel => scroll.delta.y / 50.0,
        };
        // Dragged up, it comes closer, as the wheel turned away.
        let lines = match zooms {
            true => lines - motion.delta.y / 40.0,
            false => lines,
        };
        let mut zoom = -0.12 * speed(chosen.zoom_speed);
        if chosen.invert_zoom {
            zoom = -zoom;
        }
        orbit.distance = (orbit.distance * (zoom * lines).exp()).clamp(0.15, 80.0);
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

/// While Click to send is on, from the toolbar or G, a left click on the
/// floor sends a wheeled robot or drone there, and an arm's tool. A drag
/// from there sets the way it is to face, and with Shift it goes there after
/// its other stops. Otherwise a click only tells how, so that a careless
/// click never moves the robot, and a drag turns the view, in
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
        // Esc ends it too, in the app's shortcuts.
        let done = editor.open || session.is_arm();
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
    // While it is dragged: the way it is to face. Not a real robot's, which
    // a drag never sends, nor an arm's tool.
    let aims = aims(session.is_arm(), session.is_real());
    if show.click_to_send
        && aims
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
    match released(show.click_to_send, dragged, aims) {
        Released::Send => {}
        Released::Hint => {
            show.click_hint = Some(Instant::now());
            return;
        }
        Released::Nothing => return,
    }
    let Some(p) = pressed.take() else {
        return;
    };
    let goal = [p.x as f64, p.y as f64, height];
    // An arm's goal is from its base.
    let goal = session.arm_goal(Pose::at(goal)).position;
    if session.is_arm() {
        options.tool = goal;
    }
    // Dragged on: the way it is to face there.
    let way = under_mouse(level).map(|to| to - p);
    let goal = match way.filter(|w| dragged && w.length() > 0.1 && aims) {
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

/// Whether the left button is for goals and spots, not for turning the
/// view: while Click to send is on, but not for a real robot, whose view a
/// drag always turns, and while spots are marked.
fn left_for_goals(click_to_send: bool, real: bool, marking: bool) -> bool {
    (click_to_send && !real) || marking
}

/// Whether a drag from a goal sets the way to face there: not for an arm's
/// tool, and not for a real robot, which a drag never sends.
fn aims(arm: bool, real: bool) -> bool {
    !arm && !real
}

/// What a left click or drag on the floor does, as the button comes up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Released {
    /// It goes there, facing the way dragged if it aims.
    Send,
    /// Nothing moves; a corner hint tells how to send the robot.
    Hint,
    /// Nothing: the drag turned the view.
    Nothing,
}

/// What the button coming up does, with Click to send on or off, after a
/// drag or a plain click, for a robot that `aims` with a drag.
fn released(click_to_send: bool, dragged: bool, aims: bool) -> Released {
    match (click_to_send, dragged) {
        (false, false) => Released::Hint,
        (false, true) => Released::Nothing,
        (true, true) if !aims => Released::Nothing,
        (true, _) => Released::Send,
    }
}

/// Ctrl, or Cmd on a Mac: with a drag, it zooms the view, and grabs no
/// handle.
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
    // A growing map is drawn again twice a second at most, as its picture in
    // the Navigation window. One that was cleared or hidden, or another
    // robot's, at once.
    if !same(&drawn.map, &map) {
        let cells = |m: &Option<Arc<Vec<[f64; 2]>>>| m.as_ref().map_or(0, |m| m.len());
        let robot = session.chosen();
        let gone = map.is_none() || drawn.map.is_none() || cells(&map) < cells(&drawn.map);
        let due = drawn.map_at.is_none_or(|at| at.elapsed() >= MAP_REDRAW);
        if gone || due || drawn.map_of != robot {
            drawn.map = map;
            drawn.map_at = Some(Instant::now());
            drawn.map_of = robot;
            changed.push(Kept::Map);
        }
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
        // An arm's goals are from its base.
        let goal = session.in_scene(goal);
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
    if let Some(goal) = session.goal.map(|g| session.in_scene(g)) {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_click_sends_only_with_click_to_send_on() {
        assert_eq!(released(false, false, true), Released::Hint);
        assert_eq!(released(false, true, true), Released::Nothing);
        assert_eq!(released(true, false, true), Released::Send);
        assert_eq!(released(true, false, false), Released::Send);
    }

    #[test]
    fn a_drag_sends_only_a_simulated_robot_that_aims() {
        assert_eq!(released(true, true, aims(false, false)), Released::Send);
        // A real robot: the drag turned the view.
        assert_eq!(released(true, true, aims(false, true)), Released::Nothing);
        // An arm's tool has no way to face.
        assert_eq!(released(true, true, aims(true, false)), Released::Nothing);
    }

    #[test]
    fn the_left_button_turns_a_real_robots_view() {
        assert!(left_for_goals(true, false, false));
        assert!(!left_for_goals(true, true, false));
        assert!(!left_for_goals(false, false, false));
        // Marking spots takes it, as Mark spots is for the route.
        assert!(left_for_goals(false, true, true));
    }
}
