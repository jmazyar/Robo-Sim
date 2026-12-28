//! An arm's tool in the 3D view, and the lines that its pen or welding torch
//! drew. Both are made again only when they change: the tool when another one
//! is fitted, the lines one by one as they are drawn.

use crate::session::Session;
use crate::view::to_bevy;
use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use robo_sim::Visual;
use std::collections::HashMap;

pub struct ToolsPlugin;

/// Every line is this cylinder, stretched: 1 m long and wide.
const LINE: Cylinder = Cylinder {
    radius: 0.5,
    half_height: 0.5,
};

impl Plugin for ToolsPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Drawn>()
            .add_systems(Startup, setup)
            .add_systems(
                Update,
                // In step with the arm's own shapes.
                (draw_tool, draw_lines).after(crate::view::move_shapes),
            );
    }
}

/// Holds the tool and the lines, turned as robots are: z up.
#[derive(Component)]
struct ToolRoot;

/// What is drawn now.
#[derive(Resource, Default)]
struct Drawn {
    /// What is drawn of each robot, by its number.
    robots: Vec<Kit>,
    /// One mesh for every line: a cylinder 1 m long and wide.
    line_mesh: Option<Handle<Mesh>>,
    /// One paint per colour.
    paints: HashMap<[u32; 3], Handle<StandardMaterial>>,
}

/// What is drawn of one robot: the tool on its arm, and its lines.
#[derive(Default)]
struct Kit {
    /// The session and the tool, by name, that the tool's shapes are for.
    tool_for: Option<(u32, Option<String>)>,
    /// Holds the tool's shapes, and moves with the tool link.
    tool: Option<Entity>,
    /// The session that the lines are for.
    lines_for: Option<u32>,
    /// How many lines are drawn.
    lines: usize,
    /// Holds the lines.
    group: Option<Entity>,
}

fn setup(mut commands: Commands) {
    commands.spawn((
        ToolRoot,
        Transform::from_rotation(to_bevy()),
        Visibility::default(),
    ));
}

/// One kit for each of `robots`: those of robots that are gone are taken
/// away, with what they hold.
fn fit(kits: &mut Vec<Kit>, robots: usize, commands: &mut Commands) {
    for kit in kits.iter_mut().skip(robots) {
        for held in [kit.tool.take(), kit.group.take()].into_iter().flatten() {
            commands.entity(held).despawn();
        }
    }
    kits.resize_with(robots, Kit::default);
}

/// The fitted tool's shapes of every robot with an arm, at its tool link.
fn draw_tool(
    mut commands: Commands,
    session: Res<Session>,
    mut drawn: ResMut<Drawn>,
    root: Single<Entity, With<ToolRoot>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut places: Query<&mut Transform>,
) {
    let drawn = &mut *drawn;
    let sim = session.sim();
    fit(&mut drawn.robots, sim.robots(), &mut commands);
    for (i, kit) in drawn.robots.iter_mut().enumerate() {
        let view = sim.tool_of(i);
        let name = view.as_ref().map(|v| v.tool.name.as_str());
        let same = (kit.tool_for.as_ref())
            .is_some_and(|(g, n)| *g == session.generation && n.as_deref() == name);
        let Some(view) = view.as_ref() else {
            if !same {
                if let Some(tool) = kit.tool.take() {
                    commands.entity(tool).despawn();
                }
                kit.tool_for = Some((session.generation, None));
            }
            continue;
        };
        let (p, q) = view.link;
        let at = Transform::from_translation(p.into()).with_rotation(Quat::from_array(q));
        if same {
            if let Some(tool) = kit.tool
                && let Ok(mut place) = places.get_mut(tool)
            {
                // A tool that stands still costs nothing to draw again.
                place.set_if_neq(at);
            }
            continue;
        }
        if let Some(tool) = kit.tool.take() {
            commands.entity(tool).despawn();
        }
        kit.tool_for = Some((session.generation, Some(view.tool.name.clone())));
        let visuals = sim.tool_visuals_of(i);
        if visuals.is_empty() {
            continue;
        }
        let tool = commands.spawn((at, Visibility::default())).id();
        commands.entity(*root).add_child(tool);
        for v in visuals {
            let paint = paint(&mut drawn.paints, &mut materials, v.color);
            let part = commands
                .spawn((
                    Mesh3d(meshes.add(mesh(v))),
                    MeshMaterial3d(paint),
                    Transform::default(),
                ))
                .id();
            commands.entity(tool).add_child(part);
        }
        kit.tool = Some(tool);
    }
}

/// The lines that the pens or torches of every robot drew: only the new
/// ones are added. A robot's are cleared when there are fewer, as when the
/// simulation started again.
fn draw_lines(
    mut commands: Commands,
    session: Res<Session>,
    mut drawn: ResMut<Drawn>,
    root: Single<Entity, With<ToolRoot>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let drawn = &mut *drawn;
    let sim = session.sim();
    fit(&mut drawn.robots, sim.robots(), &mut commands);
    for (i, kit) in drawn.robots.iter_mut().enumerate() {
        let strokes = sim.drawn_of(i);
        let again = kit.lines_for != Some(session.generation);
        if again || strokes.len() < kit.lines {
            if let Some(group) = kit.group.take() {
                commands.entity(group).despawn();
            }
            kit.lines = 0;
            kit.lines_for = Some(session.generation);
        }
        if strokes.len() == kit.lines {
            continue;
        }
        let group = *kit.group.get_or_insert_with(|| {
            let group = commands
                .spawn((Transform::default(), Visibility::default()))
                .id();
            commands.entity(*root).add_child(group);
            group
        });
        let cylinder = drawn.line_mesh.get_or_insert_with(|| meshes.add(LINE));
        for s in &strokes[kit.lines..] {
            let (from, to) = (Vec3::from(s.from), Vec3::from(s.to));
            let along = to - from;
            let length = along.length();
            // The cylinder stands along y.
            let rotation = match along.try_normalize() {
                Some(way) => Quat::from_rotation_arc(Vec3::Y, way),
                None => Quat::IDENTITY,
            };
            let at = Transform {
                translation: (from + to) / 2.0,
                rotation,
                // As long again as it is wide, so that lines join up.
                scale: Vec3::new(s.width, length + s.width, s.width),
            };
            let paint = paint(&mut drawn.paints, &mut materials, s.color);
            let line = commands
                .spawn((Mesh3d(cylinder.clone()), MeshMaterial3d(paint), at))
                .id();
            commands.entity(group).add_child(line);
        }
        kit.lines = strokes.len();
    }
}

/// The paint of a colour, made once.
fn paint(
    paints: &mut HashMap<[u32; 3], Handle<StandardMaterial>>,
    materials: &mut Assets<StandardMaterial>,
    [r, g, b]: [f32; 3],
) -> Handle<StandardMaterial> {
    let key = [r, g, b].map(f32::to_bits);
    let paint = paints.entry(key).or_insert_with(|| {
        materials.add(StandardMaterial {
            base_color: Color::srgb(r, g, b),
            perceptual_roughness: 0.75,
            ..default()
        })
    });
    paint.clone()
}

/// Triangles with flat shading, as the robot's own shapes.
fn mesh(v: Visual) -> Mesh {
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, v.vertices)
    .with_inserted_indices(Indices::U32(v.triangles.into_iter().flatten().collect()))
    .with_duplicated_vertices()
    .with_computed_flat_normals()
}
