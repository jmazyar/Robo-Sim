//! The world around the robot (`scenes/*.toml`).

mod people;
mod physics;
mod sensing;
mod terrain;
mod things;

pub(crate) use people::Walker;
pub(crate) use physics::{CEILING, FLOOR_GRIP, Names, fence, upright_cylinder};
pub(crate) use sensing::Air;
pub use sensing::{GasSource, Randomize, SoundSource};
pub use terrain::{HIGHEST, STEEP, Terrain};
pub(crate) use things::Things;
pub use things::{
    Button, Conveyor, Dock, Door, Drawer, Gauge, Lift, Ramp, SceneLight, Stairs, ThingKind,
    ThingReading, Trigger, Valve, daylight, sun_direction,
};

pub use crate::water::{Water, Wind};

use crate::Noise;
use crate::suite::Goal;
use anyhow::{Context, ensure};
use rapier3d::parry::shape::TypedShape;
use rapier3d::prelude::*;
use robo_msgs::{Obstacle, ObstacleShape, RobotConfig, RobotKind};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

#[derive(Clone, Debug, Default, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Scene {
    pub name: String,
    pub floor: [f32; 2],
    /// Where the robot starts: x and y in metres, and the heading in degrees:
    /// 0 along x, 90 along y.
    #[serde(default)]
    pub start: [f32; 3],
    /// Where on the Earth the scene is, for satellite positioning, compasses
    /// and barometers. None: see `Geo::default`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub geo: Option<Geo>,
    /// Water over the floor, which boats float on: `[water]`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub water: Option<Water>,
    /// Wind, which pushes drones and boats: `[wind]`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wind: Option<Wind>,
    /// Uneven ground over the floor, such as hills: `[terrain]`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub terrain: Option<Terrain>,
    #[serde(default, rename = "box", skip_serializing_if = "Vec::is_empty")]
    pub boxes: Vec<BoxItem>,
    #[serde(default, rename = "cylinder", skip_serializing_if = "Vec::is_empty")]
    pub cylinders: Vec<CylinderItem>,
    #[serde(default, rename = "mesh", skip_serializing_if = "Vec::is_empty")]
    pub meshes: Vec<MeshItem>,
    /// Spots with a name, such as "Loading station", to send the robot to.
    #[serde(default, rename = "place", skip_serializing_if = "Vec::is_empty")]
    pub places: Vec<Place>,
    /// Areas with a name, such as "Zone B": for test suites to check, and for
    /// the robot to keep out of.
    #[serde(default, rename = "zone", skip_serializing_if = "Vec::is_empty")]
    pub zones: Vec<Zone>,
    /// More robots, beside the first one, which starts at `start`. Only in a
    /// simulation.
    #[serde(default, rename = "robot", skip_serializing_if = "Vec::is_empty")]
    pub robots: Vec<SceneRobot>,
    // Things that robots work with: see `things`.
    #[serde(default, rename = "door", skip_serializing_if = "Vec::is_empty")]
    pub doors: Vec<Door>,
    #[serde(default, rename = "drawer", skip_serializing_if = "Vec::is_empty")]
    pub drawers: Vec<Drawer>,
    #[serde(default, rename = "valve", skip_serializing_if = "Vec::is_empty")]
    pub valves: Vec<Valve>,
    #[serde(default, rename = "gauge", skip_serializing_if = "Vec::is_empty")]
    pub gauges: Vec<Gauge>,
    #[serde(default, rename = "button", skip_serializing_if = "Vec::is_empty")]
    pub buttons: Vec<Button>,
    #[serde(default, rename = "conveyor", skip_serializing_if = "Vec::is_empty")]
    pub conveyors: Vec<Conveyor>,
    #[serde(default, rename = "lift", skip_serializing_if = "Vec::is_empty")]
    pub lifts: Vec<Lift>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub stairs: Vec<Stairs>,
    #[serde(default, rename = "ramp", skip_serializing_if = "Vec::is_empty")]
    pub ramps: Vec<Ramp>,
    /// Areas that do something when a robot goes into them.
    #[serde(default, rename = "trigger", skip_serializing_if = "Vec::is_empty")]
    pub triggers: Vec<Trigger>,
    /// Charging docks, where robots with a battery charge.
    #[serde(default, rename = "dock", skip_serializing_if = "Vec::is_empty")]
    pub docks: Vec<Dock>,
    /// The sun at a time of day, and lamps.
    #[serde(default, rename = "light", skip_serializing_if = "Vec::is_empty")]
    pub lights: Vec<SceneLight>,
    /// Where a gas comes out, such as CO2 from a leak: what gas sensors
    /// smell, `[[gas]]`.
    #[serde(default, rename = "gas", skip_serializing_if = "Vec::is_empty")]
    pub gases: Vec<GasSource>,
    /// What makes a sound, such as an alarm: what microphones hear,
    /// `[[sound]]`.
    #[serde(default, rename = "sound", skip_serializing_if = "Vec::is_empty")]
    pub sounds: Vec<SoundSource>,
    /// Changes the scene a little each time the simulation starts again:
    /// `[randomize]`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub randomize: Option<Randomize>,
}

/// A circle on the floor: its middle, x and y, and its radius, in metres.
pub(crate) type Circle = ([f32; 2], f32);

/// What the app and programs call a scene's first robot.
pub const MAIN: &str = "main";

/// The longest side of a floor, in metres: 196, so that a known map of
/// it, with 2 m of room around, fits the most a map covers.
pub const MOST_FLOOR: f32 = (robo_brain::MOST_CELLS as f64 * robo_brain::CELL - 4.0) as f32;

/// Where a scene is on the Earth: `[geo]` in a scene file. Its middle, x = 0
/// and y = 0 on the floor, is at `lat`, `lon` and `height`.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Geo {
    /// Latitude, in degrees: + north of the equator.
    pub lat: f64,
    /// Longitude, in degrees: + east of Greenwich.
    pub lon: f64,
    /// The floor's height above the sea, in metres.
    #[serde(default)]
    pub height: f64,
    /// Which way north is in the scene, in degrees as headings are: 0 along
    /// x, 90 along y.
    #[serde(default = "Geo::default_north")]
    pub north: f64,
}

impl Geo {
    fn default_north() -> f64 {
        90.0
    }
}

impl Default for Geo {
    /// A scene without `[geo]` lies where the equator meets the prime
    /// meridian, at sea level, with north along y: a place that belongs to
    /// nobody, far out at sea.
    fn default() -> Self {
        Self {
            lat: 0.0,
            lon: 0.0,
            height: 0.0,
            north: Self::default_north(),
        }
    }
}

/// Another robot in a scene, beside the first one.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SceneRobot {
    /// What the app and programs call it, such as "helper".
    pub name: String,
    /// Its robot, by its name in the data folder's robots, such as "amr".
    pub file: String,
    /// Where it starts: x and y in metres, and the heading in degrees.
    #[serde(default)]
    pub start: [f32; 3],
}

/// A spot with a name, to send the robot to.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Place {
    pub name: String,
    /// x and y, and for an arm's tool also the height.
    pub at: [f32; 3],
    /// The way to face there, in degrees: 0 along x, 90 along y. None for any.
    pub heading: Option<f32>,
}

/// An area on the floor with a name.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Zone {
    pub name: String,
    /// The centre: x and y.
    pub at: [f32; 2],
    /// The length along x, and the width along y.
    pub size: [f32; 2],
    /// The robot plans its way around it, as if something were there.
    #[serde(default, skip_serializing_if = "is_false")]
    pub keep_out: bool,
}

impl Place {
    /// Where to go: facing the heading there, if it has one.
    pub fn goal(&self) -> Goal {
        let at = self.at.map(f64::from);
        match self.heading {
            Some(heading) => Goal::Facing {
                at,
                heading: heading.into(),
            },
            None => Goal::At(at),
        }
    }
}

impl Zone {
    pub fn contains(&self, [x, y]: [f64; 2]) -> bool {
        let [cx, cy] = self.at.map(f64::from);
        let [l, w] = self.size.map(f64::from);
        (x - cx).abs() <= l / 2.0 && (y - cy).abs() <= w / 2.0
    }
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct BoxItem {
    /// The centre.
    pub pos: [f32; 3],
    pub size: [f32; 3],
    /// Turns it about z, in degrees.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub yaw: f32,
    /// Tilts it about its width, in degrees: a ramp, when it is flat.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub pitch: f32,
    #[serde(default, skip_serializing_if = "Surface::is_plain")]
    pub surface: Surface,
    /// In kg. Without it the object cannot be moved.
    pub mass: Option<f32>,
    /// It is made of metal: a magnet on an arm can take it.
    #[serde(default, skip_serializing_if = "is_false")]
    pub metal: bool,
    pub color: Option<[f32; 3]>,
    /// What it is, such as "crate" or "person": what a simulated camera
    /// recognizes it as.
    pub name: Option<String>,
    /// The object travels back and forth between `pos` and this x, y.
    pub walk_to: Option<[f32; 2]>,
    #[serde(default = "walking_speed", skip_serializing_if = "is_walking_speed")]
    pub speed: f32,
    /// Where on its way it starts, in metres. The way back counts too.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub walked: f32,
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CylinderItem {
    pub pos: [f32; 3],
    pub radius: f32,
    pub height: f32,
    #[serde(default, skip_serializing_if = "Surface::is_plain")]
    pub surface: Surface,
    pub mass: Option<f32>,
    /// It is made of metal: a magnet on an arm can take it.
    #[serde(default, skip_serializing_if = "is_false")]
    pub metal: bool,
    pub color: Option<[f32; 3]>,
    pub name: Option<String>,
    /// A person as tall as the cylinder, with legs, arms and a head, instead of
    /// the cylinder: for the view, the cameras and the laser scanners alike.
    /// `color` is the colour of the shirt. One that walks swings its arms and
    /// legs, and faces where it goes.
    #[serde(default, skip_serializing_if = "is_false")]
    pub person: bool,
    pub walk_to: Option<[f32; 2]>,
    #[serde(default = "walking_speed", skip_serializing_if = "is_walking_speed")]
    pub speed: f32,
    /// Where on its way it starts, in metres. The way back counts too.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub walked: f32,
}

/// A 3D model of a building, machine or object: STL, OBJ or DAE, with z up,
/// or with y up if it says so.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct MeshItem {
    /// Relative to the scene file.
    pub file: PathBuf,
    #[serde(default)]
    pub pos: [f32; 3],
    /// Turns it about z, in degrees.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub yaw: f32,
    /// 0.001 for models in millimetres.
    #[serde(default = "one", skip_serializing_if = "is_one")]
    pub scale: f32,
    #[serde(default, skip_serializing_if = "Surface::is_plain")]
    pub surface: Surface,
    /// One colour for the whole model. Without it, each part has the colour
    /// its file gives it, as OBJ files with a .mtl file and DAE files do.
    pub color: Option<[f32; 3]>,
    /// Its up is y, as in many OBJ and DAE files, not z.
    #[serde(default, skip_serializing_if = "is_false")]
    pub y_up: bool,
}

/// How lasers and depth cameras see a surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Surface {
    /// As it is.
    #[default]
    Plain,
    /// They see through it, as through glass walls and doors.
    Glass,
    /// They get nothing back from it, as from black or shiny things.
    Dark,
}

impl Surface {
    pub const ALL: [Surface; 3] = [Surface::Plain, Surface::Glass, Surface::Dark];

    fn is_plain(&self) -> bool {
        *self == Surface::Plain
    }

    pub fn name(self) -> &'static str {
        match self {
            Surface::Plain => "Plain",
            Surface::Glass => "Glass",
            Surface::Dark => "Dark",
        }
    }

    /// Its colour, unless the scene gives one.
    fn color(self) -> [f32; 3] {
        match self {
            Surface::Plain => GREY,
            Surface::Glass => [0.72, 0.86, 0.95],
            Surface::Dark => [0.09, 0.09, 0.10],
        }
    }
}

fn walking_speed() -> f32 {
    1.0
}

fn one() -> f32 {
    1.0
}

// Keep saved files short.
fn is_zero(v: &f32) -> bool {
    *v == 0.0
}

fn is_false(v: &bool) -> bool {
    !*v
}

fn is_one(v: &f32) -> bool {
    *v == 1.0
}

fn is_walking_speed(v: &f32) -> bool {
    *v == walking_speed()
}

const GREY: [f32; 3] = [0.62, 0.64, 0.68];

/// How high the walls of a scene made from a map are, in metres.
const MAP_WALL: f32 = 1.0;

impl Scene {
    /// The walls of a map as a scene, to practise in a real place. The map's
    /// cells become boxes. A lone cell inside the walls becomes a thin post: it
    /// may be the leg of a table or a chair, which the robot must not hit, and a
    /// post too many is easily removed in the editor. Lone cells outside the
    /// walls are noise, or were seen through a door, and are left out.
    pub fn from_map(map: &robo_brain::GridMap, name: &str, start: [f32; 3]) -> Self {
        use std::collections::{BTreeMap, HashSet};
        let cell = robo_brain::CELL;
        let cells: HashSet<(i32, i32)> = map
            .occupied()
            .map(|[x, y]| ((x / cell).floor() as i32, (y / cell).floor() as i32))
            .collect();
        let lone = |&(x, y): &(i32, i32)| {
            !(-1..=1).any(|dx| {
                (-1..=1).any(|dy| (dx, dy) != (0, 0) && cells.contains(&(x + dx, y + dy)))
            })
        };
        // Runs of cells along each row, then runs of the same width on top of
        // each other become one box.
        let mut rows: BTreeMap<i32, Vec<i32>> = BTreeMap::new();
        for c in cells.iter().filter(|c| !lone(c)) {
            rows.entry(c.1).or_default().push(c.0);
        }
        // (first x, last x) -> (first y, last y)
        let mut open: BTreeMap<(i32, i32), (i32, i32)> = BTreeMap::new();
        let mut done = Vec::new();
        for (&y, xs) in &mut rows {
            xs.sort_unstable();
            let mut runs = Vec::new();
            for &x in xs.iter() {
                match runs.last_mut() {
                    Some((_, last)) if *last + 1 == x => *last = x,
                    _ => runs.push((x, x)),
                }
            }
            let (kept, ended): (Vec<_>, Vec<_>) = std::mem::take(&mut open)
                .into_iter()
                .partition(|(run, (_, top))| *top + 1 == y && runs.contains(run));
            done.extend(ended);
            open = kept.into_iter().collect();
            for run in runs {
                open.entry(run).and_modify(|r| r.1 = y).or_insert((y, y));
            }
        }
        done.extend(open);
        let mut boxes: Vec<BoxItem> = done
            .into_iter()
            .map(|((x0, x1), (y0, y1))| {
                let size = [(x1 - x0 + 1) as f32, (y1 - y0 + 1) as f32].map(|n| n * cell as f32);
                BoxItem {
                    pos: [
                        x0 as f32 * cell as f32 + size[0] / 2.0,
                        y0 as f32 * cell as f32 + size[1] / 2.0,
                        MAP_WALL / 2.0,
                    ],
                    size: [size[0], size[1], MAP_WALL],
                    yaw: 0.0,
                    pitch: 0.0,
                    surface: Surface::Plain,
                    mass: None,
                    metal: false,
                    color: None,
                    name: None,
                    walk_to: None,
                    speed: walking_speed(),
                    walked: 0.0,
                }
            })
            .collect();
        // Inside the walls: within the area that the boxes cover.
        let (low, high) = boxes
            .iter()
            .fold(([f32::MAX; 2], [f32::MIN; 2]), |(low, high), b| {
                (
                    [0, 1].map(|i| low[i].min(b.pos[i] - b.size[i] / 2.0)),
                    [0, 1].map(|i| high[i].max(b.pos[i] + b.size[i] / 2.0)),
                )
            });
        let inside = |p: [f32; 2]| (0..2).all(|i| (low[i]..=high[i]).contains(&p[i]));
        let mut posts: Vec<CylinderItem> = cells
            .iter()
            .filter(|c| lone(c))
            .map(|&(x, y)| [x, y].map(|n| (f64::from(n) + 0.5) as f32 * cell as f32))
            .filter(|&p| inside(p))
            .map(|[x, y]| CylinderItem {
                pos: [x, y, MAP_WALL / 2.0],
                radius: cell as f32 / 2.0,
                height: MAP_WALL,
                surface: Surface::Plain,
                mass: None,
                metal: false,
                color: None,
                name: None,
                person: false,
                walk_to: None,
                speed: walking_speed(),
                walked: 0.0,
            })
            .collect();
        posts.sort_by(|a, b| {
            a.pos[1]
                .total_cmp(&b.pos[1])
                .then(a.pos[0].total_cmp(&b.pos[0]))
        });
        boxes.sort_by(|a, b| {
            a.pos[1]
                .total_cmp(&b.pos[1])
                .then(a.pos[0].total_cmp(&b.pos[0]))
        });
        // The floor is centred on 0, so it must reach the farthest wall.
        let far = |i: usize| {
            (boxes.iter())
                .map(|b| b.pos[i].abs() + b.size[i] / 2.0)
                .fold(start[i].abs(), f32::max)
        };
        let floor = [0, 1].map(|i| (2.0 * far(i) + 2.0).ceil());
        Self {
            name: name.to_owned(),
            floor,
            start,
            geo: None,
            boxes,
            cylinders: posts,
            ..Self::default()
        }
    }

    /// Where the robot starts, with its heading in radians.
    pub fn start_radians(&self) -> [f32; 3] {
        let [x, y, heading] = self.start;
        [x, y, heading.to_radians()]
    }

    /// The zones to keep out of, as `Brain::set_keep_out` takes them, and
    /// the ground that is too steep to go on: see `STEEP`.
    pub fn keep_out(&self) -> Vec<[f64; 4]> {
        self.keep_out_steeper(STEEP)
    }

    /// The same for the robot made from `robot`: the ground steeper than its
    /// own `max_slope`.
    pub fn keep_out_for(&self, robot: &RobotConfig) -> Vec<[f64; 4]> {
        self.keep_out_steeper(robot.max_slope().unwrap_or(STEEP))
    }

    /// The zones to keep out of, and the ground steeper than `limit`, in
    /// degrees.
    fn keep_out_steeper(&self, limit: f64) -> Vec<[f64; 4]> {
        let mut out = self.zones_kept_out();
        if let Some(t) = &self.terrain {
            out.extend(t.steep_areas(limit));
        }
        out
    }

    /// Only the zones to keep out of, as `Brain::set_keep_out` takes them.
    pub fn zones_kept_out(&self) -> Vec<[f64; 4]> {
        let area = |z: &Zone| [z.at[0], z.at[1], z.size[0], z.size[1]].map(f64::from);
        let areas = self.zones.iter().filter(|z| z.keep_out);
        areas.map(area).collect()
    }

    /// Only the ground steeper than the `max_slope` of the robot made from
    /// `robot`, as `Brain::set_steep` takes it.
    pub fn steep_for(&self, robot: &RobotConfig) -> Vec<[f64; 4]> {
        let limit = robot.max_slope().unwrap_or(STEEP);
        let steep = self.terrain.as_ref().map(|t| t.steep_areas(limit));
        steep.unwrap_or_default()
    }

    pub fn zone(&self, name: &str) -> Option<&Zone> {
        let same = |z: &&Zone| z.name.eq_ignore_ascii_case(name.trim());
        self.zones.iter().find(same)
    }

    pub fn load(path: impl AsRef<Path>) -> anyhow::Result<Self> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("cannot read scene file {}", path.display()))?;
        let mut scene =
            Self::parse(&text).with_context(|| format!("in scene file {}", path.display()))?;
        let folder = path.parent().unwrap_or(Path::new("."));
        for m in &mut scene.meshes {
            m.file = folder.join(&m.file);
        }
        if let Some(t) = &mut scene.terrain {
            t.read_picture(folder)
                .with_context(|| format!("in scene file {}", path.display()))?;
        }
        Ok(scene)
    }

    /// Writes a scene file that `load` can read.
    pub fn save(&self, path: &Path) -> anyhow::Result<()> {
        let mut scene = self.clone();
        let folder = path.parent().unwrap_or(Path::new("."));
        for m in &mut scene.meshes {
            m.file = match m.file.strip_prefix(folder) {
                Ok(inside) => inside.to_owned(),
                Err(_) => std::path::absolute(&m.file)?,
            };
        }
        // A picture's heights are read from it again.
        if let Some(t) = &mut scene.terrain
            && let Some(file) = &mut t.image
        {
            *file = match file.strip_prefix(folder) {
                Ok(inside) => inside.to_owned(),
                Err(_) => std::path::absolute(&*file)?,
            };
            t.heights.clear();
        }
        // Written next to it first, then put in its place: a crash or a full
        // disk never leaves half a file behind.
        let name = path.file_name().unwrap_or_default().to_string_lossy();
        let temporary = folder.join(format!(".{name}.saving"));
        let written = std::fs::write(&temporary, toml::to_string(&scene)?)
            .and_then(|()| std::fs::rename(&temporary, path));
        if written.is_err() {
            let _ = std::fs::remove_file(&temporary);
        }
        written.with_context(|| format!("cannot write {}", path.display()))
    }

    pub fn parse(text: &str) -> anyhow::Result<Self> {
        let scene: Self = toml::from_str(text)?;
        scene.check()?;
        Ok(scene)
    }

    /// Whether every size and number makes sense. Each message names the
    /// item, such as "box 12 ('crate')", the key and its value.
    pub fn check(&self) -> anyhow::Result<()> {
        let [fx, fy] = self.floor;
        ensure!(
            fx.is_finite() && fy.is_finite() && fx > 0.0 && fy > 0.0,
            "floor must be more than 0, not {}",
            list(&self.floor)
        );
        ensure!(
            fx <= MOST_FLOOR && fy <= MOST_FLOOR,
            "floor is {}; it can be at most {MOST_FLOOR} m a side, the most a map covers",
            list(&self.floor)
        );
        ensure!(
            self.start.iter().all(|v| v.is_finite()),
            "start is {}; it must not hold inf or nan",
            list(&self.start)
        );
        for (i, b) in self.boxes.iter().enumerate() {
            let what = item("box", i, b.name.as_deref());
            ensure!(
                b.size.iter().all(|&s| positive(s)),
                "{what}: size must be more than 0, not {}",
                list(&b.size)
            );
            numbers(&what, "pos", &b.pos)?;
            numbers(&what, "yaw", &[b.yaw])?;
            numbers(&what, "pitch", &[b.pitch])?;
            moves(&what, b.mass, b.walk_to, b.speed, b.walked)?;
        }
        for (i, c) in self.cylinders.iter().enumerate() {
            let what = item("cylinder", i, c.name.as_deref());
            ensure!(
                positive(c.radius),
                "{what}: radius must be more than 0, not {}",
                c.radius
            );
            ensure!(
                positive(c.height),
                "{what}: height must be more than 0, not {}",
                c.height
            );
            numbers(&what, "pos", &c.pos)?;
            moves(&what, c.mass, c.walk_to, c.speed, c.walked)?;
        }
        for (i, m) in self.meshes.iter().enumerate() {
            let what = format!("model {} ({})", i + 1, m.file.display());
            ensure!(
                positive(m.scale),
                "{what}: scale must be more than 0, not {}",
                m.scale
            );
            numbers(&what, "pos", &m.pos)?;
            numbers(&what, "yaw", &[m.yaw])?;
        }
        for p in &self.places {
            let what = format!("place '{}'", p.name);
            numbers(&what, "at", &p.at)?;
            numbers(&what, "heading", &[p.heading.unwrap_or_default()])?;
        }
        for z in &self.zones {
            let what = format!("zone '{}'", z.name);
            numbers(&what, "at", &z.at)?;
            ensure!(
                z.size.iter().all(|&s| positive(s)),
                "{what}: size must be more than 0, not {}",
                list(&z.size)
            );
        }
        crate::water::check(self.water.as_ref(), self.wind.as_ref())?;
        if let Some(t) = &self.terrain {
            t.check()?;
            ensure!(
                t.size[0] <= fx && t.size[1] <= fy,
                "terrain: size {} must not be larger than the floor, {}",
                list(&t.size),
                list(&self.floor)
            );
        }
        self.check_sensing()?;
        self.check_things()?;
        self.check_robots()
    }

    /// Whether each of the other robots has a name of its own, a file, and a
    /// start on the floor.
    fn check_robots(&self) -> anyhow::Result<()> {
        ensure!(
            self.robots.len() < crate::MOST_ROBOTS,
            "a scene takes up to {} robots",
            crate::MOST_ROBOTS
        );
        let [fx, fy] = self.floor;
        for (i, r) in self.robots.iter().enumerate() {
            let name = r.name.trim();
            ensure!(!name.is_empty(), "robot {}: name must not be empty", i + 1);
            let what = format!("robot '{name}'");
            ensure!(
                !name.eq_ignore_ascii_case(MAIN),
                "{what}: '{MAIN}' is the first robot's name; choose another"
            );
            let same = |o: &SceneRobot| o.name.trim().eq_ignore_ascii_case(name);
            ensure!(
                !self.robots[..i].iter().any(same),
                "{what}: two robots have this name"
            );
            ensure!(!r.file.trim().is_empty(), "{what}: file must name a robot");
            numbers(&what, "start", &r.start)?;
            let [x, y, _] = r.start;
            ensure!(
                x.abs() <= fx / 2.0 && y.abs() <= fy / 2.0,
                "{what}: start {} is not on the floor",
                list(&r.start)
            );
        }
        Ok(())
    }

    /// The other robot called `name`, if there is one.
    pub fn robot(&self, name: &str) -> Option<&SceneRobot> {
        let same = |r: &&SceneRobot| r.name.trim().eq_ignore_ascii_case(name.trim());
        self.robots.iter().find(same)
    }

    /// What the robot's brain may know in advance. That leaves out walking
    /// people. Arms get positions relative to their base, and are not kept away
    /// from loose objects, which they may have to pick up. So are the arms
    /// that robots carry, though their robot's positions are in the scene.
    pub fn obstacles(&self, robot: &RobotConfig) -> anyhow::Result<Vec<Obstacle>> {
        let arm = matches!(robot.kind, RobotKind::Arm(_));
        // What an arm can pick up is loose; for other robots it is in the way.
        let takes = robot.arm().is_some();
        let loose = |mass: Option<f32>| takes && mass.is_some();
        let mut out = Vec::new();
        for b in &self.boxes {
            // Ramps are driven over.
            if b.walk_to.is_none() && b.pitch == 0.0 {
                out.push(Obstacle {
                    position: b.pos.map(f64::from),
                    yaw: b.yaw.to_radians().into(),
                    shape: ObstacleShape::Box(b.size.map(f64::from)),
                    loose: loose(b.mass),
                });
            }
        }
        for c in &self.cylinders {
            if c.walk_to.is_none() {
                out.push(Obstacle {
                    position: c.pos.map(f64::from),
                    yaw: 0.0,
                    shape: ObstacleShape::Cylinder {
                        radius: c.radius.into(),
                        height: c.height.into(),
                    },
                    loose: loose(c.mass),
                });
            }
        }
        let [x, y, heading] = self.start;
        let heading = heading.to_radians();
        let base = if arm {
            Pose::from_parts(Vector::new(x, y, 0.0), Rotation::from_rotation_z(heading))
        } else {
            Pose::IDENTITY
        };
        for m in &self.meshes {
            let yaw = m.yaw.to_radians();
            let at = Pose::from_parts(m.pos.into(), Rotation::from_rotation_z(yaw));
            let turn = base.rotation.inverse() * at.rotation;
            let (mut vertices, mut triangles) = (Vec::new(), Vec::new());
            for part in m.load()? {
                let TypedShape::TriMesh(mesh) = part.1.as_typed_shape() else {
                    continue;
                };
                let first = vertices.len() as u32;
                vertices.extend(
                    mesh.vertices()
                        .iter()
                        .map(|v| (turn * (part.0 * *v)).to_array()),
                );
                triangles.extend(mesh.indices().iter().map(|t| t.map(|i| i + first)));
            }
            out.push(Obstacle {
                position: m.pos.map(f64::from),
                yaw: yaw.into(),
                shape: ObstacleShape::Mesh {
                    vertices,
                    triangles,
                },
                loose: false,
            });
        }
        for o in &mut out {
            let p = base.inverse() * Vector::from(o.position.map(|v| v as f32));
            o.position = p.to_array().map(f64::from);
            o.yaw -= f64::from(if arm { heading } else { 0.0 });
        }
        Ok(out)
    }

    /// How far a point is from the nearest box or cylinder, and from the way
    /// of every walking one. Leaves out 3D models, things such as docks and
    /// lifts, which robots go onto, and hills: see `clearance_among`.
    pub fn clearance(&self, p: [f32; 2]) -> f32 {
        let boxes = self.boxes.iter().map(|b| {
            let (sin, cos) = b.yaw.to_radians().sin_cos();
            let ends = [Some([b.pos[0], b.pos[1]]), b.walk_to];
            let near = nearest(ends, p);
            let (x, y) = (p[0] - near[0], p[1] - near[1]);
            let (x, y) = (x * cos + y * sin, y * cos - x * sin);
            let dx = (x.abs() - b.size[0] / 2.0).max(0.0);
            dx.hypot((y.abs() - b.size[1] / 2.0).max(0.0))
        });
        let cylinders = self.cylinders.iter().map(|c| {
            let near = nearest([Some([c.pos[0], c.pos[1]]), c.walk_to], p);
            (p[0] - near[0]).hypot(p[1] - near[1]) - c.radius
        });
        boxes.chain(cylinders).fold(f32::INFINITY, f32::min)
    }

    /// Circles around the 3D models and the things, such as doors, lifts
    /// and stairs, that cover each whatever its place means: its middle or
    /// an end. For `clearance_among`, to work out once.
    pub(crate) fn footprints(&self) -> Vec<Circle> {
        let mut out = Vec::new();
        for m in &self.meshes {
            // A model that cannot be read is not built either.
            let Ok((low, high)) = m.bounds() else {
                continue;
            };
            let middle = [(low[0] + high[0]) / 2.0, (low[1] + high[1]) / 2.0];
            let (sin, cos) = m.yaw.to_radians().sin_cos();
            let x = m.pos[0] + middle[0] * cos - middle[1] * sin;
            let y = m.pos[1] + middle[0] * sin + middle[1] * cos;
            let radius = (high[0] - low[0]).hypot(high[1] - low[1]) / 2.0;
            out.push(([x, y], radius));
        }
        let flat = |at: [f32; 3]| [at[0], at[1]];
        let room = |size: [f32; 2]| size[0].hypot(size[1]);
        for d in &self.doors {
            out.push((d.at, d.width));
        }
        for d in &self.drawers {
            let size = room([d.size[0], d.size[1]]);
            out.push((flat(d.at), size + d.travel));
        }
        for v in &self.valves {
            out.push((flat(v.at), v.radius));
        }
        for g in &self.gauges {
            out.push((flat(g.at), g.radius));
        }
        for b in &self.buttons {
            out.push((flat(b.at), 0.1));
        }
        for c in &self.conveyors {
            out.push((c.at, room([c.size[0], c.size[1]])));
        }
        for l in &self.lifts {
            out.push((l.at, room(l.size)));
        }
        for s in &self.stairs {
            out.push((s.at, room([s.steps as f32 * s.run, s.width])));
        }
        for r in &self.ramps {
            out.push((r.at, room([r.length, r.width])));
        }
        for d in &self.docks {
            out.push((d.at, room(d.size)));
        }
        out
    }

    /// `clearance`, also from the `footprints` worked out before, and 0 on
    /// raised ground: for putting new things where nothing else is.
    pub(crate) fn clearance_among(&self, p: [f32; 2], footprints: &[Circle]) -> f32 {
        // Ground higher than this buries what is put on the floor.
        const RAISED: f32 = 0.05;
        let ground = self.terrain.as_ref().and_then(|t| t.height_at(p));
        if ground.is_some_and(|h| h > RAISED) {
            return 0.0;
        }
        let others = footprints.iter().map(|(at, r)| {
            let (x, y) = (p[0] - at[0], p[1] - at[1]);
            x.hypot(y) - r
        });
        others.fold(self.clearance(p), f32::min)
    }

    /// A place between half and all of `far` metres from `from`, with room for
    /// something `size` metres around it, or `from` itself if there is none.
    pub(crate) fn nearby(
        &self,
        from: [f32; 2],
        size: f32,
        far: f32,
        free: impl Fn([f32; 2]) -> bool,
        random: &mut Noise,
    ) -> [f32; 2] {
        let half = self.floor.map(|f| f / 2.0 - size);
        let footprints = self.footprints();
        for _ in 0..50 {
            let (sin, cos) = (std::f32::consts::TAU * random.uniform()).sin_cos();
            let length = far * (0.5 + 0.5 * random.uniform());
            let to = [from[0] + length * cos, from[1] + length * sin];
            let inside = to[0].abs() < half[0] && to[1].abs() < half[1];
            if inside && free(to) && self.clearance_among(to, &footprints) > size + 0.05 {
                return to;
            }
        }
        from
    }
}

/// Numbers as a scene file has them, such as [1, 0, 1].
fn list(v: &[f32]) -> String {
    let all: Vec<String> = v.iter().map(f32::to_string).collect();
    format!("[{}]", all.join(", "))
}

/// How a message names an item, counted from 1: "box 12 ('crate')".
fn item(kind: &str, i: usize, name: Option<&str>) -> String {
    match name {
        Some(name) => format!("{kind} {} ('{name}')", i + 1),
        None => format!("{kind} {}", i + 1),
    }
}

fn positive(v: f32) -> bool {
    v.is_finite() && v > 0.0
}

/// The values of `key` must be numbers: not inf or nan.
fn numbers(what: &str, key: &str, v: &[f32]) -> anyhow::Result<()> {
    let shown = match v {
        [one] => one.to_string(),
        _ => list(v),
    };
    ensure!(
        v.iter().all(|v| v.is_finite()),
        "{what}: {key} is {shown}; it must not hold inf or nan"
    );
    Ok(())
}

/// The mass of an object, and how it walks.
fn moves(
    what: &str,
    mass: Option<f32>,
    walk_to: Option<[f32; 2]>,
    speed: f32,
    walked: f32,
) -> anyhow::Result<()> {
    if let Some(m) = mass {
        ensure!(positive(m), "{what}: mass must be more than 0, not {m}");
    }
    if let Some(to) = walk_to {
        numbers(what, "walk_to", &to)?;
    }
    ensure!(
        speed.is_finite() && speed >= 0.0,
        "{what}: speed must be 0 or more, not {speed}"
    );
    numbers(what, "walked", &[walked])
}

/// The point closest to `p` on the line between two ends.
fn nearest(ends: [Option<[f32; 2]>; 2], p: [f32; 2]) -> [f32; 2] {
    let a = ends[0].unwrap_or_default();
    let b = ends[1].unwrap_or(a);
    let way = [b[0] - a[0], b[1] - a[1]];
    let length = way[0] * way[0] + way[1] * way[1];
    let s = if length > 0.0 {
        (((p[0] - a[0]) * way[0] + (p[1] - a[1]) * way[1]) / length).clamp(0.0, 1.0)
    } else {
        0.0
    };
    [a[0] + s * way[0], a[1] + s * way[1]]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn walls_of_a_map_become_few_boxes() {
        let mut map = robo_brain::GridMap::around([0.0, 0.0]);
        let mut wall = |p: [f64; 2]| map.add_ray(p, p, true);
        for i in -20..=20 {
            let v = f64::from(i) * 0.1 + 0.05;
            for p in [[v, -1.95], [v, 2.05], [-1.95, v], [2.05, v]] {
                wall(p);
            }
        }
        // Noise far away, and the leg of a table in the room.
        wall([6.05, 6.05]);
        wall([0.55, -0.45]);
        let scene = Scene::from_map(&map, "Room", [0.0, 0.0, 0.0]);
        assert_eq!(scene.boxes.len(), 4, "{:?}", scene.boxes);
        let [leg] = &scene.cylinders[..] else {
            panic!("{:?}", scene.cylinders)
        };
        assert!((leg.pos[0] - 0.55).abs() < 1e-3 && (leg.pos[1] + 0.45).abs() < 1e-3);
        // 2.1 m to the farthest wall, twice, and 2 m to spare.
        assert_eq!(scene.floor, [7.0, 7.0]);
        let area: f32 = scene.boxes.iter().map(|b| b.size[0] * b.size[1]).sum();
        assert!((area - 4.0 * 4.1 * 0.1).abs() < 0.1, "{area}");
        // It loads like any other scene.
        Scene::parse(&toml::to_string(&scene).unwrap()).unwrap();
    }

    #[test]
    fn a_wrong_size_names_the_item_and_its_value() {
        let text = "name = \"Test\"\nfloor = [10.0, 10.0]\n\
                    [[box]]\npos = [0.0, 0.0, 0.5]\nsize = [1.0, 1.0, 1.0]\n\
                    [[box]]\npos = [2.0, 0.0, 0.5]\nsize = [1.0, 0.0, 1.0]\nname = \"crate\"\n";
        let error = Scene::parse(text).unwrap_err().to_string();
        assert_eq!(
            error,
            "box 2 ('crate'): size must be more than 0, not [1, 0, 1]"
        );
        let walker = "name = \"Test\"\nfloor = [10.0, 10.0]\n\
                      [[cylinder]]\npos = [0.0, 0.0, 0.9]\nradius = 0.3\nheight = 1.8\n\
                      person = true\nwalk_to = [3.0, 0.0]\nspeed = -1.0\n";
        let error = Scene::parse(walker).unwrap_err().to_string();
        assert_eq!(error, "cylinder 1: speed must be 0 or more, not -1");
    }

    #[test]
    fn a_box_with_yaw_90_stands_turned_a_quarter_turn() {
        let text = "name = \"Test\"\nfloor = [10.0, 10.0]\n\
                    [[box]]\npos = [0.0, 0.0, 0.5]\nsize = [2.0, 0.2, 1.0]\nyaw = 90\n";
        let scene = Scene::parse(text).unwrap();
        // Long along y now, and thin along x.
        assert!(scene.clearance([0.0, 0.9]) < 1e-3);
        assert!((scene.clearance([0.9, 0.0]) - 0.8).abs() < 1e-3);
        let mut world = PhysicsWorld::new();
        let (_, colors, ..) = scene.build(&mut world).unwrap();
        // The floor first, then the box.
        let body = world.colliders[colors[1].0].parent().unwrap();
        let along = world.bodies[body].position().rotation * Vector::X;
        assert!((along - Vector::Y).length() < 1e-4, "{along:?}");
    }

    /// Writes the files into a folder of their own, and loads the first as
    /// a 3D model. Returns the colours of its parts.
    fn colors_of(test: &str, files: &[(&str, &str)]) -> Vec<Option<[f32; 3]>> {
        let dir = std::env::temp_dir().join(format!("robo-colors-{}-{test}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for (name, text) in files {
            std::fs::write(dir.join(name), text).unwrap();
        }
        let model = MeshItem {
            file: dir.join(files[0].0),
            pos: [0.0; 3],
            yaw: 0.0,
            scale: 1.0,
            surface: Surface::Plain,
            color: None,
            y_up: false,
        };
        let parts = model.load().unwrap();
        std::fs::remove_dir_all(&dir).ok();
        parts.into_iter().map(|p| p.2).collect()
    }

    fn has(colors: &[Option<[f32; 3]>], want: [f32; 3]) -> bool {
        let same = |c: [f32; 3]| (0..3).all(|i| (c[i] - want[i]).abs() < 1e-3);
        colors.iter().flatten().any(|&c| same(c))
    }

    const OBJ: &str = "mtllib parts.mtl
o red
usemtl red
v 0 0 0
v 1 0 0
v 0 1 0
f 1 2 3
o blue
usemtl blue
v 0 0 1
v 1 0 1
v 0 1 1
f 4 5 6
";

    const MTL: &str = "newmtl red
Kd 1.0 0.0 0.0
newmtl blue
Kd 0.0 0.0 1.0
";

    #[test]
    fn obj_models_keep_the_colours_of_their_mtl_file() {
        let colors = colors_of("obj", &[("parts.obj", OBJ), ("parts.mtl", MTL)]);
        assert!(has(&colors, [1.0, 0.0, 0.0]), "{colors:?}");
        assert!(has(&colors, [0.0, 0.0, 1.0]), "{colors:?}");
    }

    const DAE: &str = r##"<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <created>2026-01-01T00:00:00</created>
    <modified>2026-01-01T00:00:00</modified>
    <unit name="meter" meter="1"/>
    <up_axis>Z_UP</up_axis>
  </asset>
  <library_effects>
    <effect id="green-fx">
      <profile_COMMON>
        <technique sid="common">
          <lambert>
            <diffuse><color sid="diffuse">0 1 0 1</color></diffuse>
          </lambert>
        </technique>
      </profile_COMMON>
    </effect>
  </library_effects>
  <library_materials>
    <material id="green" name="green">
      <instance_effect url="#green-fx"/>
    </material>
  </library_materials>
  <library_geometries>
    <geometry id="tri" name="tri">
      <mesh>
        <source id="tri-pos">
          <float_array id="tri-pos-array" count="9">0 0 0 1 0 0 0 1 0</float_array>
          <technique_common>
            <accessor source="#tri-pos-array" count="3" stride="3">
              <param name="X" type="float"/>
              <param name="Y" type="float"/>
              <param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <vertices id="tri-vtx">
          <input semantic="POSITION" source="#tri-pos"/>
        </vertices>
        <triangles material="paint" count="1">
          <input semantic="VERTEX" source="#tri-vtx" offset="0"/>
          <p>0 1 2</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="scene" name="scene">
      <node id="part" name="part">
        <instance_geometry url="#tri">
          <bind_material>
            <technique_common>
              <instance_material symbol="paint" target="#green"/>
            </technique_common>
          </bind_material>
        </instance_geometry>
      </node>
    </visual_scene>
  </library_visual_scenes>
  <scene>
    <instance_visual_scene url="#scene"/>
  </scene>
</COLLADA>
"##;

    #[test]
    fn other_robots_are_saved_and_loaded() {
        let text = "name = \"Two\"\nfloor = [10.0, 10.0]\n\n[[robot]]\nname = \"helper\"\n\
                    file = \"amr\"\nstart = [2.0, 1.0, 90.0]\n";
        let scene = Scene::parse(text).unwrap();
        let helper = SceneRobot {
            name: "helper".into(),
            file: "amr".into(),
            start: [2.0, 1.0, 90.0],
        };
        assert_eq!(scene.robots, [helper]);
        assert!(scene.robot("Helper").is_some());
        let again = Scene::parse(&toml::to_string(&scene).unwrap()).unwrap();
        assert_eq!(again, scene);
        // A scene without them writes none.
        let alone = Scene {
            robots: Vec::new(),
            ..scene
        };
        assert!(!toml::to_string(&alone).unwrap().contains("robot"));
    }

    #[test]
    fn other_robots_need_names_of_their_own() {
        let robot = |name: &str, x: f32| SceneRobot {
            name: name.into(),
            file: "amr".into(),
            start: [x, 0.0, 0.0],
        };
        let mut scene = Scene::parse("name = \"Two\"\nfloor = [10.0, 10.0]\n").unwrap();
        scene.robots = vec![robot("helper", 1.0), robot("helper", 2.0)];
        let why = scene.check().unwrap_err().to_string();
        assert!(why.contains("two robots have this name"), "{why}");
        scene.robots = vec![robot("main", 1.0)];
        assert!(scene.check().is_err());
        scene.robots = vec![robot("far", 8.0)];
        let why = scene.check().unwrap_err().to_string();
        assert!(why.contains("not on the floor"), "{why}");
        scene.robots = vec![robot("helper", 1.0), robot("other", 2.0)];
        scene.check().unwrap();
    }

    #[test]
    fn a_floor_or_ground_too_large_is_refused() {
        let huge = Scene::parse("name = \"Huge\"\nfloor = [500.0, 10.0]\n");
        let why = huge.unwrap_err().to_string();
        assert!(why.contains("at most 196"), "{why}");
        let ground = "name = \"Hill\"\nfloor = [10.0, 10.0]\n[terrain]\nsize = [20.0, 4.0]\n\
                      cells = [2, 2]\nheights = [0.0, 0.0, 0.0, 0.0]\n";
        let why = Scene::parse(ground).unwrap_err().to_string();
        assert!(why.contains("larger than the floor"), "{why}");
        Scene::parse(&ground.replace("20.0, 4.0", "10.0, 4.0")).unwrap();
    }

    #[test]
    fn clearance_keeps_away_from_doors_and_hills() {
        let text = "name = \"Yard\"\nfloor = [20.0, 20.0]\n\
                    [[door]]\nname = \"front\"\nat = [3.0, 0.0]\nwidth = 1.0\n\
                    [terrain]\nsize = [4.0, 4.0]\ncells = [2, 2]\n\
                    heights = [0.0, 0.0, 1.0, 1.0]\n";
        let scene = Scene::parse(text).unwrap();
        // Where the door swings.
        let around = scene.footprints();
        assert!(scene.clearance_among([3.5, 0.5], &around) < 0.0);
        assert!(scene.clearance_among([6.0, 0.0], &around) > 1.5);
        // On the hill, 0.5 m high there.
        assert_eq!(scene.clearance_among([0.0, 0.0], &around), 0.0);
    }

    #[test]
    fn dae_models_keep_their_diffuse_colour() {
        let colors = colors_of("dae", &[("part.dae", DAE)]);
        assert_eq!(colors.len(), 1, "{colors:?}");
        assert!(has(&colors, [0.0, 1.0, 0.0]), "{colors:?}");
    }
}
