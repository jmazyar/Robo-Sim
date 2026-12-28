//! Where the arm's tool can reach, in the 3D view: a see-through layer at a
//! chosen height above the arm's base, green where the tool reaches pointing
//! down, to pick from above, and blue where it reaches only at a slant, with
//! faint rings for the edge of the reach at several heights. The map is
//! worked out in the background, once per arm and tool. After that the layer
//! only moves along with the arm's base, so it costs nearly nothing.

use crate::Show;
use crate::session::Session;
use crate::view::to_bevy;
use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use bevy_egui::egui;
use robo_brain::kinematics::Chain;
use robo_brain::reach::{DOWN, REACH, ReachMap, ReachOptions};
use robo_msgs::{Arm, Tool, ToolName};
use std::hash::{DefaultHasher, Hash, Hasher};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::sync::{Arc, Mutex};

/// What the switches for the reach tell when the pointer rests on them.
pub const TIP: &str = "Shades where the arm's tool can reach. Green: pointing down. Blue: only \
                       at a slant.";
/// While the map is worked out.
pub const WORKING: &str = "Working out the reach…";
const NOT_COUNTED: &str = "Things in the way are not counted.";
const FAILED: &str = "The reach could not be worked out for this arm.";

/// The colours of the cells where the tool reaches pointing down, and only
/// at a slant.
const DOWN_COLOUR: [u8; 3] = [70, 205, 100];
const SLANT_COLOUR: [u8; 3] = [80, 145, 255];

/// How many heights get a ring.
const RINGS: usize = 6;

/// How far the layer is above its height, so that it does not flicker with a
/// table there.
const LIFT: f32 = 0.005;

/// The corners of a cell's square, for half its width.
const CORNERS: [[f32; 2]; 4] = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];

pub struct ReachPlugin;

impl Plugin for ReachPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Reach>()
            .add_systems(Startup, setup)
            .add_systems(
                Update,
                // In step with the robot's own shapes.
                (compute, draw).chain().after(crate::view::move_shapes),
            );
    }
}

/// The work in the background: a flag that stops it, and where its map
/// arrives.
type Job = (Arc<AtomicBool>, Mutex<Receiver<Option<ReachMap>>>);

/// The arm's reach, once it is worked out, and the height that is shown.
#[derive(Resource, Default)]
pub struct Reach {
    /// The session and the tool fitted when the map was last asked for.
    seen: Option<(u32, Option<ToolName>)>,
    /// What the map is for, from `key_of`.
    key: Option<u64>,
    job: Option<Job>,
    map: Option<Arc<ReachMap>>,
    /// Counts up when the map changes.
    version: u64,
    /// The level shown, in metres above the arm's base.
    pub height: f64,
}

impl Reach {
    /// Whether the map is being worked out, or is about to be.
    pub fn working(&self) -> bool {
        self.job.is_some() || self.key.is_none()
    }

    pub fn map(&self) -> Option<&ReachMap> {
        self.map.as_deref()
    }

    /// The height of the level shown, kept within the map, and which level
    /// of the map it is.
    pub fn level(&self) -> Option<(f64, usize)> {
        let map = self.map()?;
        let (low, high) = map.heights();
        let height = self.height.clamp(low, high - map.cell / 2.0);
        Some((height, map.layer(height)?))
    }

    /// Starts working out the map for `arm` with `tool`, in place of what
    /// was worked on.
    fn start(&mut self, arm: &Arm, tool: Tool, carried: bool, key: u64) {
        self.cancel();
        self.key = Some(key);
        self.map = None;
        self.version += 1;
        let arm = arm.clone();
        let stop = Arc::new(AtomicBool::new(false));
        let halt = Arc::clone(&stop);
        let (send, receive) = mpsc::channel();
        std::thread::spawn(move || {
            let _ = send.send(work(&arm, &tool, carried, &halt));
        });
        self.job = Some((stop, Mutex::new(receive)));
    }

    fn cancel(&mut self) {
        if let Some((stop, _)) = self.job.take() {
            stop.store(true, Ordering::Relaxed);
        }
    }

    /// For a robot without an arm.
    fn forget(&mut self) {
        self.cancel();
        self.key = None;
        if self.map.take().is_some() {
            self.version += 1;
        }
    }

    /// The map, once the work is done: None in it if there is none.
    fn finished(&mut self) -> Option<Option<ReachMap>> {
        let (_, inbox) = self.job.as_mut()?;
        let got = match inbox.get_mut() {
            Ok(inbox) => inbox.try_recv(),
            Err(_) => Err(TryRecvError::Disconnected),
        };
        match got {
            Ok(map) => {
                self.job = None;
                Some(map)
            }
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => {
                self.job = None;
                Some(None)
            }
        }
    }
}

/// What the map depends on: the arm's model, its tool, where it sits on a
/// robot and the pose it starts in.
fn key_of(arm: &Arm, tool: &Tool) -> u64 {
    let mut hash = DefaultHasher::new();
    arm.urdf.hash(&mut hash);
    arm.tool_link.hash(&mut hash);
    tool.name.hash(&mut hash);
    let numbers = [tool.offset, tool.rotation, arm.mount];
    for v in numbers.iter().flatten().chain(&arm.home) {
        v.to_bits().hash(&mut hash);
    }
    arm.mount_yaw.to_bits().hash(&mut hash);
    hash.finish()
}

/// Works out the map, on its own thread. None if it was stopped, or if the
/// arm's model cannot be read.
fn work(arm: &Arm, tool: &Tool, carried: bool, stop: &AtomicBool) -> Option<ReachMap> {
    let mut chain = Chain::of(arm).ok()?;
    chain.set_tool(tool);
    // An arm robot stands on its table; an arm that a robot carries may
    // reach down to the floor beside it.
    let below = if carried { arm.mount[2].max(0.0) } else { 0.0 };
    let options = ReachOptions {
        floor: -below - 0.01,
        ..ReachOptions::default()
    };
    robo_brain::reach::compute(&chain, &arm.home, &options, stop)
}

/// Starts working out the map when the arm or its tool changes while the
/// reach is shown, and takes the map once it is ready. Most frames it only
/// compares two numbers.
fn compute(session: Res<Session>, show: Res<Show>, mut reach: ResMut<Reach>) {
    let reach = &mut *reach;
    if let Some(map) = reach.finished() {
        reach.map = map.map(Arc::new);
        reach.version += 1;
    }
    if !show.reach {
        return;
    }
    let fitted = session.view.tool.map(|f| f.name);
    let seen = Some((session.generation, fitted));
    if reach.seen == seen {
        return;
    }
    reach.seen = seen;
    let Some(arm) = session.cfg.arm() else {
        reach.forget();
        return;
    };
    // A tool that the arm does not list: the one that it starts with.
    let tool = fitted.and_then(|f| arm.tool(f.as_str()));
    let tool = tool.unwrap_or_else(|| arm.fitted_at_start());
    let key = key_of(arm, &tool);
    if reach.key != Some(key) {
        let carried = session.cfg.carried_arm().is_some();
        reach.start(arm, tool, carried, key);
    }
}

/// Holds the layer: it is put where the arm's base is.
#[derive(Component)]
struct Layer;

/// The squares of one kind of cell: `DOWN`, or `REACH` for those that the
/// tool reaches only at a slant.
#[derive(Component)]
struct Cells(u8);

/// The rings at several heights, and a drawing with no lines for when the
/// reach is not shown: kept drawings show whatever their parent's
/// visibility.
#[derive(Component)]
struct Rings(Handle<GizmoAsset>);

/// What the layer shows now.
#[derive(Default)]
struct Drawn {
    /// The map's version and the level that the squares are of.
    cells: Option<(u64, usize)>,
    /// The map's version that the rings are of, and their drawing.
    rings: Option<(u64, Handle<GizmoAsset>)>,
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut drawings: ResMut<Assets<GizmoAsset>>,
) {
    let layer = commands
        .spawn((Layer, Transform::default(), Visibility::Hidden))
        .id();
    // Until there is a map: a mesh with no triangles is better not drawn.
    let stand_in = meshes.add(Rectangle::new(0.01, 0.01));
    for (kind, [r, g, b]) in [(DOWN, DOWN_COLOUR), (REACH, SLANT_COLOUR)] {
        let paint = materials.add(StandardMaterial {
            base_color: Color::srgba_u8(r, g, b, 90),
            unlit: true,
            alpha_mode: AlphaMode::Blend,
            double_sided: true,
            cull_mode: None,
            ..default()
        });
        let cells = commands
            .spawn((
                Cells(kind),
                Mesh3d(stand_in.clone()),
                MeshMaterial3d(paint),
                Transform::default(),
                Visibility::Hidden,
            ))
            .id();
        commands.entity(layer).add_child(cells);
    }
    let empty = drawings.add(GizmoAsset::new());
    let rings = Gizmo {
        handle: empty.clone(),
        ..default()
    };
    let rings = commands.spawn((Rings(empty), rings)).id();
    commands.entity(layer).add_child(rings);
}

/// Puts the layer where the arm's base is, every frame, and makes its
/// squares and rings again only when the map or the level changes.
#[allow(clippy::too_many_arguments)]
fn draw(
    session: Res<Session>,
    show: Res<Show>,
    reach: Res<Reach>,
    mut drawn: Local<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut drawings: ResMut<Assets<GizmoAsset>>,
    layer: Single<(&mut Transform, &mut Visibility), With<Layer>>,
    mut cells: Query<(&Cells, &mut Mesh3d, &mut Transform, &mut Visibility), Without<Layer>>,
    rings: Single<(&Rings, &mut Gizmo)>,
) {
    let drawn = &mut *drawn;
    let map = reach.map().filter(|_| show.reach && session.has_arm());
    let version = reach.version;
    if let Some(map) = map
        && drawn.rings.as_ref().is_none_or(|(v, _)| *v != version)
    {
        drawn.rings = Some((version, drawings.add(rings_of(map))));
    }
    let (empty, mut gizmo) = rings.into_inner();
    let want = match (map, &drawn.rings) {
        (Some(_), Some((_, shown))) => shown,
        _ => &empty.0,
    };
    if gizmo.handle != *want {
        gizmo.handle = want.clone();
    }
    let (mut place, mut seen) = layer.into_inner();
    let (Some(map), Some((height, level))) = (map, reach.level()) else {
        seen.set_if_neq(Visibility::Hidden);
        return;
    };
    seen.set_if_neq(Visibility::Inherited);
    place.set_if_neq(arm_place(&session));
    let now = Some((version, level));
    let again = drawn.cells != now;
    drawn.cells = now;
    let found = if again { map.level(height) } else { Vec::new() };
    for (kind, mut mesh, mut at, mut seen) in &mut cells {
        at.set_if_neq(Transform::from_xyz(0.0, 0.0, height as f32));
        if !again {
            continue;
        }
        let (corners, triangles) = quads(&found, kind.0, map.cell * 0.9);
        if corners.is_empty() {
            seen.set_if_neq(Visibility::Hidden);
            continue;
        }
        mesh.0 = meshes.add(squares(corners, triangles));
        seen.set_if_neq(Visibility::Inherited);
    }
}

/// Where the arm's base is in the 3D view: an arm robot's base, or where
/// the arm is fixed on a robot that carries it, level, and lower while the
/// robot sits.
fn arm_place(session: &Session) -> Transform {
    let sim = session.sim();
    let pose = sim.truth().pose;
    let at = Vec3::from(pose.position.map(|v| v as f32));
    let (at, turn) = match session.cfg.carried_arm() {
        None => (at, Quat::from_array(pose.orientation.map(|v| v as f32))),
        Some(arm) => {
            let level = Quat::from_rotation_z(pose.yaw() as f32);
            let mount = Vec3::from(arm.mount.map(|v| v as f32));
            let floor = Vec3::new(at.x, at.y, -sim.sunk());
            let yaw = Quat::from_rotation_z(arm.mount_yaw.to_radians() as f32);
            (floor + level * mount, level * yaw)
        }
    };
    Transform {
        translation: to_bevy() * at,
        rotation: to_bevy() * turn,
        ..default()
    }
}

/// A square `size` wide around each cell of `kind` in `cells`, a little
/// above the level: their corners, and two triangles each.
fn quads(cells: &[([f64; 2], u8)], kind: u8, size: f64) -> (Vec<[f32; 3]>, Vec<u32>) {
    let half = (size / 2.0) as f32;
    let mut corners = Vec::new();
    let mut triangles = Vec::new();
    for ([x, y], _) in cells.iter().filter(|(_, k)| *k == kind) {
        let (x, y) = (*x as f32, *y as f32);
        let first = corners.len() as u32;
        for [dx, dy] in CORNERS {
            corners.push([x + dx * half, y + dy * half, LIFT]);
        }
        triangles.extend([0, 1, 2, 0, 2, 3].map(|i| first + i));
    }
    (corners, triangles)
}

/// The squares as one mesh, facing up.
fn squares(corners: Vec<[f32; 3]>, triangles: Vec<u32>) -> Mesh {
    let up: Vec<[f32; 3]> = vec![[0.0, 0.0, 1.0]; corners.len()];
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, corners)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, up)
    .with_inserted_indices(Indices::U32(triangles))
}

/// The edge of the reach at several heights, as faint lines.
fn rings_of(map: &ReachMap) -> GizmoAsset {
    let mut drawing = GizmoAsset::new();
    let colour = Color::srgba(1.0, 1.0, 1.0, 0.3);
    let (low, high) = map.heights();
    let step = (high - low) / RINGS as f64;
    for i in 0..RINGS {
        let z = low + (i as f64 + 0.5) * step;
        let point = |[x, y]: [f64; 2]| Vec3::new(x as f32, y as f32, z as f32);
        for [a, b] in map.outline(z) {
            drawing.line(point(a), point(b), colour);
        }
    }
    drawing
}

/// The reach at the height set, as a picture for the view from above in
/// Move the arm. Made again only when the map or the level changes.
pub struct Picture {
    texture: egui::TextureHandle,
    /// The map's version and the level that it shows.
    of: (u64, usize),
    /// x and y of its low corner, then of its high corner, in metres from
    /// the arm's base.
    pub area: [f64; 4],
}

impl Picture {
    /// The picture for now: `was`, or a new one if that is out of date.
    /// None when the reach is not shown, or there is no map.
    pub fn now(was: Option<Self>, ctx: &egui::Context, reach: &Reach, on: bool) -> Option<Self> {
        let map = reach.map().filter(|_| on)?;
        let (height, level) = reach.level()?;
        let of = (reach.version, level);
        if was.as_ref().is_some_and(|p| p.of == of) {
            return was;
        }
        let (image, area) = picture(map, height);
        let options = egui::TextureOptions::NEAREST;
        let texture = match was {
            Some(mut p) => {
                p.texture.set(image, options);
                p.texture
            }
            None => ctx.load_texture("arm reach", image, options),
        };
        Some(Self { texture, of, area })
    }

    pub fn id(&self) -> egui::TextureId {
        self.texture.id()
    }
}

/// One level as a picture, one pixel per cell, with the row of the
/// largest y first, and the area that it spans, as for `Picture::area`.
fn picture(map: &ReachMap, height: f64) -> (egui::ColorImage, [f64; 4]) {
    let [nx, ny, _] = map.size;
    let mut pixels = vec![egui::Color32::TRANSPARENT; nx * ny];
    for ([x, y], kind) in map.level(height) {
        let i = ((x - map.low[0]) / map.cell) as usize;
        let j = ((y - map.low[1]) / map.cell) as usize;
        if i < nx && j < ny {
            pixels[(ny - 1 - j) * nx + i] = colour32(kind, 110);
        }
    }
    let [x0, y0, _] = map.low;
    let (x1, y1) = (x0 + nx as f64 * map.cell, y0 + ny as f64 * map.cell);
    (egui::ColorImage::new([nx, ny], pixels), [x0, y0, x1, y1])
}

/// The colour of a kind of cell, `alpha` opaque.
fn colour32(kind: u8, alpha: u8) -> egui::Color32 {
    let [r, g, b] = if kind == DOWN {
        DOWN_COLOUR
    } else {
        SLANT_COLOUR
    };
    egui::Color32::from_rgba_unmultiplied(r, g, b, alpha)
}

/// Under Move the arm: the switch for the reach, the height of the level
/// shown and what the colours mean.
pub fn controls(ui: &mut egui::Ui, on: &mut bool, reach: &mut Reach) {
    ui.separator();
    ui.checkbox(on, "Show where the tool can reach")
        .on_hover_text(TIP);
    if !*on {
        return;
    }
    if reach.working() {
        ui.weak(WORKING);
        return;
    }
    let Some(map) = reach.map() else {
        ui.weak(FAILED);
        return;
    };
    let (low, high) = map.heights();
    let range = low..=high - map.cell / 2.0;
    let slider = egui::Slider::new(&mut reach.height, range)
        .text("Height above the base")
        .suffix(" m")
        .fixed_decimals(2);
    ui.add(slider);
    ui.horizontal(|ui| {
        ui.colored_label(colour32(DOWN, 255), "■ pointing down");
        ui.colored_label(colour32(REACH, 255), "■ only at a slant");
    });
    ui.weak(NOT_COUNTED);
}

#[cfg(test)]
mod tests {
    use super::*;
    use robo_msgs::RobotConfig;

    #[test]
    fn the_map_is_worked_out_again_for_another_tool_or_mount() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(include_str!("../../../robots/arm6.toml"))?;
        let arm = cfg.arm().expect("an arm");
        let tools = arm.tools();
        let first = key_of(arm, &tools[0]);
        assert_eq!(first, key_of(arm, &tools[0]));
        assert_ne!(first, key_of(arm, &tools[1]));
        let mut moved = arm.clone();
        moved.mount = [0.1, 0.0, 0.3];
        assert_ne!(first, key_of(&moved, &tools[0]));
        let mut turned = arm.clone();
        turned.mount_yaw = 90.0;
        assert_ne!(first, key_of(&turned, &tools[0]));
        Ok(())
    }

    #[test]
    fn each_cell_gets_one_square() {
        let cells: [([f64; 2], u8); 3] = [
            ([0.0, 0.0], DOWN),
            ([0.04, 0.0], REACH),
            ([0.08, 0.0], DOWN),
        ];
        let (corners, triangles) = quads(&cells, DOWN, 0.04);
        assert_eq!(corners.len(), 2 * 4);
        assert_eq!(triangles.len(), 2 * 6);
        assert!(triangles.iter().all(|i| (*i as usize) < corners.len()));
        assert_eq!(quads(&cells, REACH, 0.04).0.len(), 4);
        assert!(quads(&[], DOWN, 0.04).0.is_empty());
    }
}
