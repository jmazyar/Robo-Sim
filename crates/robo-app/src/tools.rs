//! An arm's tool in the 3D view, and the lines that its pen or welding torch
//! drew. Both are made again only when they change: the tool when another one
//! is fitted, the lines one by one as they are drawn.

use crate::session::Session;
use crate::view::{mesh, to_bevy};
use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use robo_sim::Stroke;
use std::collections::HashMap;
use std::f32::consts::TAU;

pub struct ToolsPlugin;

/// Every line is this cylinder, stretched: 1 m long and wide.
const LINE: Cylinder = Cylinder {
    radius: 0.5,
    half_height: 0.5,
};

/// Lines are joined into meshes this many at a time.
const JOIN: usize = 256;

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
    /// How many of them are joined into meshes, `JOIN` at a time; the
    /// others are drawn one by one, by these.
    joined: usize,
    loose: Vec<Entity>,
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
                    Mesh3d(meshes.add(mesh(v.vertices, v.triangles))),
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
            kit.joined = 0;
            kit.loose.clear();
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
        // Every `JOIN` lines become one mesh for each colour, so that even
        // thousands of them are few things to draw.
        while strokes.len() - kit.joined >= JOIN {
            let lines = &strokes[kit.joined..kit.joined + JOIN];
            for (color, parts) in join_lines(lines) {
                let paint = paint(&mut drawn.paints, &mut materials, color);
                let form = Mesh3d(meshes.add(parts.mesh()));
                let joined = commands.spawn((form, MeshMaterial3d(paint), Transform::default()));
                let joined = joined.id();
                commands.entity(group).add_child(joined);
            }
            // Those drawn one by one so far are among them.
            for line in kit.loose.drain(..) {
                commands.entity(line).despawn();
            }
            kit.joined += JOIN;
        }
        let cylinder = drawn.line_mesh.get_or_insert_with(|| meshes.add(LINE));
        for s in &strokes[kit.lines.max(kit.joined)..] {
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
            kit.loose.push(line);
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

/// The sides of a joined line, around.
const SIDES: usize = 12;

/// Lines joined into one mesh: corners, their normals, and triangles.
#[derive(Default)]
struct Joined {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    indices: Vec<u32>,
}

impl Joined {
    /// A line as a tube with closed ends, as the cylinder that draws a
    /// line alone: as long again as it is wide, so that lines join up.
    fn add(&mut self, s: &Stroke) {
        let (from, to) = (Vec3::from(s.from), Vec3::from(s.to));
        let way = (to - from).try_normalize().unwrap_or(Vec3::Y);
        let half = way * ((to - from).length() + s.width) / 2.0;
        let middle = (from + to) / 2.0;
        let radius = s.width / 2.0;
        let (u, v) = way.any_orthonormal_pair();
        let around = |j: usize| {
            let (sin, cos) = (TAU * j as f32 / SIDES as f32).sin_cos();
            u * cos + v * sin
        };
        // Triangles face out, so that their front shows.
        let flip = u.cross(v).dot(way) < 0.0;
        let face = |[a, b, c]: [u32; 3]| if flip { [a, c, b] } else { [a, b, c] };
        // The side: a pair of corners for each step around.
        let first = self.positions.len() as u32;
        for j in 0..SIDES {
            let out = around(j);
            for end in [middle - half, middle + half] {
                self.positions.push((end + out * radius).to_array());
                self.normals.push(out.to_array());
            }
        }
        for j in 0..SIDES as u32 {
            let (a, c) = (first + 2 * j, first + 2 * ((j + 1) % SIDES as u32));
            self.indices.extend(face([a, c, a + 1]));
            self.indices.extend(face([a + 1, c, c + 1]));
        }
        // The ends: a middle, and the corners around it.
        for (end, out) in [(middle - half, -1.0), (middle + half, 1.0)] {
            let centre = self.positions.len() as u32;
            self.positions.push(end.to_array());
            self.normals.push((way * out).to_array());
            for j in 0..SIDES {
                self.positions.push((end + around(j) * radius).to_array());
                self.normals.push((way * out).to_array());
            }
            for j in 0..SIDES as u32 {
                let (a, b) = (centre + 1 + j, centre + 1 + (j + 1) % SIDES as u32);
                let turn = match out > 0.0 {
                    true => [centre, a, b],
                    false => [centre, b, a],
                };
                self.indices.extend(face(turn));
            }
        }
    }

    fn mesh(self) -> Mesh {
        let mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::RENDER_WORLD,
        );
        let mesh = mesh.with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, self.positions);
        let mesh = mesh.with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, self.normals);
        mesh.with_inserted_indices(Indices::U32(self.indices))
    }
}

/// `lines` joined into one mesh for each colour.
fn join_lines(lines: &[Stroke]) -> Vec<([f32; 3], Joined)> {
    let mut by_colour: HashMap<[u32; 3], ([f32; 3], Joined)> = HashMap::new();
    for s in lines {
        let key = s.color.map(f32::to_bits);
        let (_, joined) = by_colour
            .entry(key)
            .or_insert_with(|| (s.color, Joined::default()));
        joined.add(s);
    }
    by_colour.into_values().collect()
}
