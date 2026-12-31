//! The changes themselves, without a window.

use bevy::math::{Quat, Vec2, Vec3};
use robo_sim::Scene;
use robo_sim::scene::{
    BoxItem, CylinderItem, GasSource, Place, SoundSource, Surface, ThingKind, Zone,
};
use std::path::Path;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Item {
    Box(usize),
    Cylinder(usize),
    /// Where the robot starts.
    Start,
    /// A spot with a name, to send the robot to.
    Place(usize),
    /// An area with a name.
    Zone(usize),
    /// Where one of the scene's other robots starts.
    Robot(usize),
    /// A door, a valve, a lift or another thing of the scene, by its kind and
    /// its number.
    Thing(ThingKind, usize),
    /// Where a gas comes out, for gas sensors to smell.
    Gas(usize),
    /// What makes a sound, for microphones to hear.
    Sound(usize),
}

const CRATE: [f32; 3] = [0.76, 0.58, 0.36];
const SHELF: [f32; 3] = [0.25, 0.42, 0.68];
const PERSON: [f32; 3] = [0.90, 0.45, 0.20];
/// How wide the frame around a gas or sound source is, in metres.
const SOURCE: f32 = 0.4;
/// How steep a ready-made ramp is, in degrees.
const RAMP: f32 = 7.0;

pub fn new_box(at: Vec2, size: [f32; 3]) -> BoxItem {
    BoxItem {
        pos: [at.x, at.y, size[2] / 2.0],
        size,
        yaw: 0.0,
        pitch: 0.0,
        surface: Surface::Plain,
        mass: None,
        metal: false,
        color: None,
        name: None,
        walk_to: None,
        speed: 1.0,
        walked: 0.0,
    }
}

pub fn new_cylinder(at: Vec2, radius: f32, height: f32) -> CylinderItem {
    CylinderItem {
        pos: [at.x, at.y, height / 2.0],
        radius,
        height,
        surface: Surface::Plain,
        mass: None,
        metal: false,
        color: None,
        name: None,
        person: false,
        walk_to: None,
        speed: 1.0,
        walked: 0.0,
    }
}

/// Adds one of the ready-made things.
pub fn add(scene: &mut Scene, what: &str, at: Vec2) -> Item {
    if let Some(mark) = add_mark(scene, what, at) {
        return mark;
    }
    let colored = |size, color| BoxItem {
        color: Some(color),
        ..new_box(at, size)
    };
    match what {
        "Pillar" => scene.cylinders.push(new_cylinder(at, 0.3, 2.0)),
        "Person" => scene.cylinders.push(CylinderItem {
            color: Some(PERSON),
            person: true,
            walk_to: Some([at.x + 3.0, at.y]),
            speed: 0.7,
            ..new_cylinder(at, 0.25, 1.8)
        }),
        "Wall" => scene.boxes.push(new_box(at, [4.0, 0.2, 2.0])),
        "Shelf" => scene.boxes.push(colored([4.0, 1.0, 2.0], SHELF)),
        "Table" => scene.boxes.push(new_box(at, [1.2, 0.8, 0.75])),
        // A tilted plate, sunk until its top is 1 cm below the floor at the low
        // end, as the edge of a real ramp is thin: castors meet its slope.
        "Ramp" => {
            let (sin, cos) = RAMP.to_radians().sin_cos();
            scene.boxes.push(BoxItem {
                pitch: RAMP,
                pos: [at.x, at.y, sin - 0.03 * cos - 0.01],
                ..new_box(at, [2.0, 1.2, 0.06])
            })
        }
        "Sill" => scene.boxes.push(new_box(at, [0.1, 1.0, 0.03])),
        "Glass wall" => scene.boxes.push(BoxItem {
            surface: Surface::Glass,
            ..new_box(at, [4.0, 0.05, 2.0])
        }),
        _ => scene.boxes.push(BoxItem {
            mass: Some(8.0),
            ..colored([0.5; 3], CRATE)
        }),
    }
    let item = match what {
        "Pillar" | "Person" => Item::Cylinder(scene.cylinders.len() - 1),
        _ => Item::Box(scene.boxes.len() - 1),
    };
    // What a simulated camera recognizes them as.
    let name = match what {
        "Person" | "Shelf" | "Table" | "Crate" => Some(what.to_lowercase()),
        _ => None,
    };
    match item {
        Item::Box(i) => scene.boxes[i].name = name,
        Item::Cylinder(i) => scene.cylinders[i].name = name,
        _ => {}
    }
    if let Some(free) = free_place(scene, item, at) {
        place(scene, item, free);
    }
    item
}

/// Adds a door, a valve, a lift or another thing, as it comes ready-made.
pub fn add_thing(scene: &mut Scene, kind: ThingKind, at: Vec2) -> Item {
    Item::Thing(kind, scene.add_thing(kind, at.to_array()))
}

/// Adds a place, a zone or a zone to keep out of. They are only marks on the
/// floor: the robot can go through them.
fn add_mark(scene: &mut Scene, what: &str, at: Vec2) -> Option<Item> {
    match what {
        "Place" => {
            let places: Vec<_> = scene.places.iter().map(|p| p.name.as_str()).collect();
            let place = Place {
                name: new_name(&places, "Place"),
                at: [at.x, at.y, 0.0],
                heading: None,
            };
            scene.places.push(place);
            Some(Item::Place(scene.places.len() - 1))
        }
        "Zone" | "Keep out" => {
            let zones: Vec<_> = scene.zones.iter().map(|z| z.name.as_str()).collect();
            let zone = Zone {
                name: new_name(&zones, what),
                at: at.to_array(),
                size: [2.0, 2.0],
                keep_out: what == "Keep out",
            };
            scene.zones.push(zone);
            Some(Item::Zone(scene.zones.len() - 1))
        }
        "Gas source" => {
            scene.gases.push(GasSource {
                at: [at.x, at.y, 0.5],
                rate: 1000.0,
                kind: "co2".to_owned(),
            });
            Some(Item::Gas(scene.gases.len() - 1))
        }
        "Sound source" => {
            scene.sounds.push(SoundSource {
                at: [at.x, at.y, 1.0],
                loudness: 85.0,
                kind: "alarm".to_owned(),
            });
            Some(Item::Sound(scene.sounds.len() - 1))
        }
        _ => None,
    }
}

/// "Place 3": the first number that no other one has.
pub fn new_name(taken: &[&str], kind: &str) -> String {
    (1..)
        .map(|n| format!("{kind} {n}"))
        .find(|name| !taken.contains(&name.as_str()))
        .unwrap_or_default()
}

/// The closest place to `near` where an item does not stand in another one.
pub fn free_place(scene: &Scene, item: Item, near: Vec2) -> Option<Vec2> {
    let (_, size, _) = bounds(scene, item)?;
    let mut others = scene.clone();
    remove(&mut others, item);
    let radius = size[0].hypot(size[1]) / 2.0;
    (0..20)
        .flat_map(|ring| {
            let far = 0.5 * ring as f32;
            (0..8)
                .map(move |i| near + far * Vec2::from_angle(i as f32 * std::f32::consts::FRAC_PI_4))
        })
        .map(|p| rounded(p, 0.1))
        .find(|p| others.clearance(p.to_array()) > radius)
}

/// The box around an item: centre, size and yaw in radians. None if it is
/// gone.
pub fn bounds(scene: &Scene, item: Item) -> Option<([f32; 3], [f32; 3], f32)> {
    Some(match item {
        Item::Box(i) => {
            let b = scene.boxes.get(i)?;
            (b.pos, b.size, b.yaw.to_radians())
        }
        Item::Cylinder(i) => {
            let c = scene.cylinders.get(i)?;
            let d = 2.0 * c.radius;
            (c.pos, [d, d, c.height], 0.0)
        }
        Item::Start => {
            let [x, y, yaw] = scene.start;
            ([x, y, 0.2], [0.8, 0.8, 0.4], yaw.to_radians())
        }
        Item::Place(i) => {
            let p = scene.places.get(i)?;
            let yaw = p.heading.unwrap_or(0.0).to_radians();
            ([p.at[0], p.at[1], 0.05], [0.5, 0.5, 0.1], yaw)
        }
        Item::Zone(i) => {
            let z = scene.zones.get(i)?;
            ([z.at[0], z.at[1], 0.01], [z.size[0], z.size[1], 0.02], 0.0)
        }
        Item::Robot(i) => {
            let [x, y, yaw] = scene.robots.get(i)?.start;
            ([x, y, 0.2], [0.8, 0.8, 0.4], yaw.to_radians())
        }
        Item::Thing(kind, i) => scene.thing_box(kind, i)?,
        Item::Gas(i) => (scene.gases.get(i)?.at, [SOURCE; 3], 0.0),
        Item::Sound(i) => (scene.sounds.get(i)?.at, [SOURCE; 3], 0.0),
    })
}

/// What a ray hits first, and how far away.
pub fn pick(scene: &Scene, from: Vec3, dir: Vec3) -> Option<(Item, f32)> {
    let boxes = (0..scene.boxes.len()).map(Item::Box);
    let cylinders = (0..scene.cylinders.len()).map(Item::Cylinder);
    let places = (0..scene.places.len()).map(Item::Place);
    let zones = (0..scene.zones.len()).map(Item::Zone);
    let robots = (0..scene.robots.len()).map(Item::Robot);
    let gases = (0..scene.gases.len()).map(Item::Gas);
    let sounds = (0..scene.sounds.len()).map(Item::Sound);
    let of_kind = |k: ThingKind| (0..scene.count_of(k)).map(move |i| Item::Thing(k, i));
    let things = ThingKind::ALL.into_iter().flat_map(of_kind);
    boxes
        .chain(cylinders)
        .chain(things)
        .chain([Item::Start])
        .chain(robots)
        .chain(places)
        .chain(zones)
        .chain(gases)
        .chain(sounds)
        .filter_map(|item| {
            let (pos, size, yaw) = bounds(scene, item)?;
            let turn = Quat::from_rotation_z(-yaw);
            let (from, dir) = (turn * (from - Vec3::from(pos)), turn * dir);
            let half = Vec3::from(size) / 2.0;
            let (a, b) = ((-half - from) / dir, (half - from) / dir);
            let near = a.min(b).max_element();
            let far = a.max(b).min_element();
            (near <= far && near > 0.0).then_some((item, near))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
}

/// Moves an item to a place on the floor. People keep the same way to walk.
pub fn place(scene: &mut Scene, item: Item, to: Vec2) {
    let shift = |pos: &mut [f32; 3], walk: &mut Option<[f32; 2]>| {
        let by = to - Vec2::new(pos[0], pos[1]);
        (pos[0], pos[1]) = (to.x, to.y);
        if let Some(w) = walk {
            *w = [w[0] + by.x, w[1] + by.y];
        }
    };
    match item {
        Item::Box(i) => {
            if let Some(b) = scene.boxes.get_mut(i) {
                shift(&mut b.pos, &mut b.walk_to);
            }
        }
        Item::Cylinder(i) => {
            if let Some(c) = scene.cylinders.get_mut(i) {
                shift(&mut c.pos, &mut c.walk_to);
            }
        }
        Item::Start => (scene.start[0], scene.start[1]) = (to.x, to.y),
        Item::Place(i) => {
            if let Some(p) = scene.places.get_mut(i) {
                (p.at[0], p.at[1]) = (to.x, to.y);
            }
        }
        Item::Zone(i) => {
            if let Some(z) = scene.zones.get_mut(i) {
                z.at = to.to_array();
            }
        }
        Item::Robot(i) => {
            if let Some(r) = scene.robots.get_mut(i) {
                (r.start[0], r.start[1]) = (to.x, to.y);
            }
        }
        Item::Thing(kind, i) => scene.move_thing(kind, i, to.to_array()),
        Item::Gas(i) => {
            if let Some(g) = scene.gases.get_mut(i) {
                (g.at[0], g.at[1]) = (to.x, to.y);
            }
        }
        Item::Sound(i) => {
            if let Some(s) = scene.sounds.get_mut(i) {
                (s.at[0], s.at[1]) = (to.x, to.y);
            }
        }
    }
}

/// Turns an item by `by` degrees. Its angle stays from -180 to 180 degrees.
pub fn turn(scene: &mut Scene, item: Item, by: f32) {
    match item {
        Item::Box(i) => {
            if let Some(b) = scene.boxes.get_mut(i) {
                b.yaw = wrapped(b.yaw + by);
            }
        }
        Item::Cylinder(_) | Item::Zone(_) | Item::Gas(_) | Item::Sound(_) => {}
        Item::Start => scene.start[2] = wrapped(scene.start[2] + by),
        Item::Place(i) => {
            if let Some(p) = scene.places.get_mut(i) {
                p.heading = Some(wrapped(p.heading.unwrap_or(0.0) + by));
            }
        }
        Item::Robot(i) => {
            if let Some(r) = scene.robots.get_mut(i) {
                r.start[2] = wrapped(r.start[2] + by);
            }
        }
        Item::Thing(kind, i) => scene.turn_thing(kind, i, by),
    }
}

/// An angle in degrees, turned into the range from -180 to 180.
fn wrapped(degrees: f32) -> f32 {
    (degrees + 180.0).rem_euclid(360.0) - 180.0
}

pub fn remove(scene: &mut Scene, item: Item) {
    match item {
        Item::Box(i) if i < scene.boxes.len() => {
            scene.boxes.remove(i);
        }
        Item::Cylinder(i) if i < scene.cylinders.len() => {
            scene.cylinders.remove(i);
        }
        Item::Place(i) if i < scene.places.len() => {
            scene.places.remove(i);
        }
        Item::Zone(i) if i < scene.zones.len() => {
            scene.zones.remove(i);
        }
        Item::Robot(i) if i < scene.robots.len() => {
            scene.robots.remove(i);
        }
        Item::Thing(kind, i) => scene.remove_thing(kind, i),
        Item::Gas(i) if i < scene.gases.len() => {
            scene.gases.remove(i);
        }
        Item::Sound(i) if i < scene.sounds.len() => {
            scene.sounds.remove(i);
        }
        _ => {}
    }
}

/// Adds a copy beside the original.
pub fn duplicate(scene: &mut Scene, item: Item) -> Option<Item> {
    let (pos, size, _) = bounds(scene, item)?;
    let copy = match item {
        Item::Box(i) => {
            scene.boxes.push(scene.boxes[i].clone());
            Item::Box(scene.boxes.len() - 1)
        }
        Item::Cylinder(i) => {
            scene.cylinders.push(scene.cylinders[i].clone());
            Item::Cylinder(scene.cylinders.len() - 1)
        }
        Item::Place(i) => {
            let taken: Vec<_> = scene.places.iter().map(|p| p.name.as_str()).collect();
            let name = new_name(&taken, "Place");
            scene.places.push(Place {
                name,
                ..scene.places[i].clone()
            });
            Item::Place(scene.places.len() - 1)
        }
        Item::Zone(i) => {
            let taken: Vec<_> = scene.zones.iter().map(|z| z.name.as_str()).collect();
            let name = new_name(&taken, "Zone");
            scene.zones.push(Zone {
                name,
                ..scene.zones[i].clone()
            });
            Item::Zone(scene.zones.len() - 1)
        }
        Item::Thing(kind, i) => Item::Thing(kind, scene.copy_thing(kind, i)?),
        Item::Gas(i) => {
            scene.gases.push(scene.gases[i].clone());
            Item::Gas(scene.gases.len() - 1)
        }
        Item::Sound(i) => {
            scene.sounds.push(scene.sounds[i].clone());
            Item::Sound(scene.sounds.len() - 1)
        }
        // A robot needs a name of its own: Robots > Add a robot here adds one.
        Item::Start | Item::Robot(_) => return None,
    };
    place(scene, copy, Vec2::new(pos[0], pos[1] - size[1] - 0.5));
    Some(copy)
}

pub fn rounded(v: Vec2, snap: f32) -> Vec2 {
    if snap <= 0.0 {
        return v;
    }
    // Through f64, so that 0.3 does not become 0.30000001.
    let round = |v: f32| {
        let per_metre = (1.0 / f64::from(snap)).round();
        ((f64::from(v) * per_metre).round() / per_metre) as f32
    };
    Vec2::new(round(v.x), round(v.y))
}

/// The file name for a scene name.
pub fn file_name(name: &str) -> String {
    let plain: String = (name.trim().to_lowercase().chars())
        .map(|c| if c.is_alphanumeric() { c } else { '_' })
        .collect();
    plain.trim_matches('_').to_owned()
}

pub fn save(scene: &Scene, file: &Path) -> anyhow::Result<()> {
    if let Some(folder) = file.parent() {
        std::fs::create_dir_all(folder)?;
    }
    scene.save(file)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scene() -> Scene {
        Scene::parse("name = \"Test\"\nfloor = [10.0, 10.0]\nstart = [-4.0, 0.0, 0.0]\n").unwrap()
    }

    #[test]
    fn picks_the_first_thing_in_the_way() {
        let mut s = scene();
        let shelf = add(&mut s, "Shelf", Vec2::new(0.0, 2.0));
        let pillar = add(&mut s, "Pillar", Vec2::new(0.0, 0.0));
        place(&mut s, pillar, Vec2::ZERO);
        let from = Vec3::new(0.0, -5.0, 1.0);
        assert_eq!(pick(&s, from, Vec3::Y).unwrap().0, pillar);
        assert_eq!(pick(&s, from + Vec3::X, Vec3::Y).unwrap().0, shelf);
        // Turned by 90 degrees, the shelf is not there any more.
        turn(&mut s, shelf, 90.0);
        assert!(pick(&s, from + Vec3::X, Vec3::Y).is_none());
        let above = Vec3::new(-4.0, 0.0, 5.0);
        assert_eq!(pick(&s, above, -Vec3::Z).unwrap().0, Item::Start);
    }

    #[test]
    fn changes_survive_the_file() {
        let mut s = scene();
        let person = add(&mut s, "Person", Vec2::new(1.0, 1.0));
        place(&mut s, person, rounded(Vec2::new(2.313, -0.48), 0.1));
        assert_eq!(s.cylinders[0].pos, [2.3, -0.5, 0.9]);
        assert_eq!(s.cylinders[0].walk_to, Some([5.3, -0.5]));
        assert_eq!(s.cylinders[0].name.as_deref(), Some("person"));
        assert!(s.cylinders[0].person);
        let crate_ = add(&mut s, "Crate", Vec2::ZERO);
        let copy = duplicate(&mut s, crate_).unwrap();
        remove(&mut s, crate_);
        assert_eq!((copy, s.boxes.len()), (Item::Box(1), 1));
        // Not inside the one that is there.
        let [x, y, _] = s.boxes[0].pos;
        let next = add(&mut s, "Crate", Vec2::new(x, y));
        let gap = Vec3::from(bounds(&s, next).unwrap().0).distance(s.boxes[0].pos.into());
        assert!(gap > 0.5, "{gap}");
        let file = std::env::temp_dir().join(format!("robo-scene-{}.toml", std::process::id()));
        save(&s, &file).unwrap();
        let text = std::fs::read_to_string(&file).unwrap();
        assert_eq!(Scene::load(&file).unwrap(), s, "{text}");
        std::fs::remove_file(file).unwrap();
        assert!(text.contains("2.3") && !text.contains("2.2999"), "{text}");
    }

    #[test]
    fn places_and_zones_have_their_own_names() {
        let mut s = scene();
        let place = add(&mut s, "Place", Vec2::new(1.0, 2.0));
        assert_eq!(place, Item::Place(0));
        assert_eq!(duplicate(&mut s, place), Some(Item::Place(1)));
        assert_eq!(s.places[1].name, "Place 2");
        remove(&mut s, place);
        assert_eq!(add(&mut s, "Place", Vec2::ZERO), Item::Place(1));
        assert_eq!(s.places[1].name, "Place 1");
        turn(&mut s, Item::Place(0), 90.0);
        assert_eq!(s.places[0].heading, Some(90.0));
        let zone = add(&mut s, "Keep out", Vec2::new(3.0, 0.0));
        assert!(s.zones[0].keep_out && s.zones[0].contains([3.5, 0.5]));
        assert_eq!(s.keep_out(), vec![[3.0, 0.0, 2.0, 2.0]]);
        let above = Vec3::new(3.0, 0.0, 5.0);
        assert_eq!(pick(&s, above, -Vec3::Z).unwrap().0, zone);
        let file = std::env::temp_dir().join(format!("robo-marks-{}.toml", std::process::id()));
        save(&s, &file).unwrap();
        assert_eq!(Scene::load(&file).unwrap(), s);
        std::fs::remove_file(file).unwrap();
    }

    #[test]
    fn other_robots_move_turn_and_go() {
        let mut s = scene();
        s.robots.push(robo_sim::scene::SceneRobot {
            name: "helper".into(),
            file: "amr".into(),
            start: [2.0, 1.0, 0.0],
        });
        let above = Vec3::new(2.0, 1.0, 5.0);
        let robot = pick(&s, above, -Vec3::Z).unwrap().0;
        assert_eq!(robot, Item::Robot(0));
        place(&mut s, robot, Vec2::new(-1.0, 3.0));
        turn(&mut s, robot, 190.0);
        assert_eq!(s.robots[0].start, [-1.0, 3.0, -170.0]);
        assert_eq!(duplicate(&mut s, robot), None);
        remove(&mut s, robot);
        assert!(s.robots.is_empty());
    }

    #[test]
    fn doors_and_valves_are_picked_copied_and_removed() {
        let mut s = scene();
        let door = add_thing(&mut s, ThingKind::Door, Vec2::new(2.0, -2.0));
        assert_eq!(door, Item::Thing(ThingKind::Door, 0));
        let (pos, ..) = bounds(&s, door).unwrap();
        let above = Vec3::new(pos[0], pos[1], 5.0);
        assert_eq!(pick(&s, above, -Vec3::Z).unwrap().0, door);
        let copy = duplicate(&mut s, door).unwrap();
        assert_eq!(copy, Item::Thing(ThingKind::Door, 1));
        assert_eq!(s.doors[1].name, "Door 2");
        place(&mut s, copy, Vec2::new(-1.0, 3.0));
        let (moved, ..) = bounds(&s, copy).unwrap();
        assert!(Vec2::new(moved[0], moved[1]).distance(Vec2::new(-1.0, 3.0)) < 1e-4);
        remove(&mut s, door);
        assert_eq!(s.doors.len(), 1);
        let valve = add_thing(&mut s, ThingKind::Valve, Vec2::new(3.0, 0.0));
        turn(&mut s, valve, 90.0);
        assert_eq!(s.valves[0].yaw, 90.0);
        s.check().unwrap();
    }

    #[test]
    fn a_charging_dock_is_placed_turned_and_copied() {
        let mut s = scene();
        let dock = add_thing(&mut s, ThingKind::Dock, Vec2::new(1.0, 1.0));
        assert_eq!(dock, Item::Thing(ThingKind::Dock, 0));
        turn(&mut s, dock, 90.0);
        assert_eq!(s.docks[0].yaw, 90.0);
        assert!(bounds(&s, dock).is_some());
        place(&mut s, dock, Vec2::new(-2.0, 0.5));
        assert_ne!(s.docks[0].at, [1.0, 1.0]);
        let copy = duplicate(&mut s, dock).unwrap();
        assert_eq!(copy, Item::Thing(ThingKind::Dock, 1));
        assert_ne!(s.docks[0].name, s.docks[1].name);
        s.check().unwrap();
    }

    #[test]
    fn file_names_are_plain() {
        assert_eq!(file_name("  My warehouse / 2 "), "my_warehouse___2");
        assert_eq!(file_name("../.."), "");
    }
}
