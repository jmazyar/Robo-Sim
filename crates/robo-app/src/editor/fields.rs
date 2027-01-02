//! The numbers of the selected item.

use super::changes::Item;
use crate::library::Angles;
use crate::text_menu;
use bevy_egui::egui;
use robo_sim::Scene;
use robo_sim::scene::{HIGHEST, Surface, Terrain, Water, Wind};
use std::path::{Path, PathBuf};

/// A number to drag or type. Returns whether it is still changing.
pub fn number(
    ui: &mut egui::Ui,
    v: &mut f32,
    range: std::ops::RangeInclusive<f32>,
    unit: &str,
) -> bool {
    let shown = ui.add(
        egui::DragValue::new(v)
            .speed(0.02)
            .range(range)
            .max_decimals(2)
            .suffix(unit),
    );
    shown.dragged() || shown.has_focus()
}

/// An angle in degrees, shown and typed in the chosen unit, from `-limit` to
/// `limit` degrees. Returns whether it is still changing.
pub fn angle(ui: &mut egui::Ui, degrees: &mut f32, limit: f32, angles: Angles) -> bool {
    let shown = |v: f32| angles.show(v.into()) as f32;
    let before = shown(*degrees);
    let mut value = before;
    let range = -shown(limit)..=shown(limit);
    let busy = number(ui, &mut value, range, angles.unit());
    if value != before {
        *degrees = angles.take(value.into()) as f32;
    }
    busy
}

/// Everything about the selected item, with angles in the chosen unit.
/// Returns whether a value is still changing, and whether the item should go.
pub fn fields(ui: &mut egui::Ui, scene: &mut Scene, item: Item, angles: Angles) -> (bool, bool) {
    let (mut busy, mut gone) = (false, false);
    let place = -200.0..=200.0;
    egui::Grid::new("fields").num_columns(4).show(ui, |ui| {
        let mut row = |ui: &mut egui::Ui, name: &str, values: &mut [&mut f32], range, unit| {
            ui.label(name);
            for v in values {
                let range: std::ops::RangeInclusive<f32> = Clone::clone(&range);
                busy |= number(ui, v, range, unit);
            }
            ui.end_row();
        };
        let turn = |ui: &mut egui::Ui, name: &str, degrees: &mut f32, limit: f32| {
            ui.label(name);
            let busy = angle(ui, degrees, limit, angles);
            ui.end_row();
            busy
        };
        match item {
            Item::Start => {
                let [x, y, yaw] = &mut scene.start;
                let turning = turn(ui, "Turn", yaw, 360.0);
                row(ui, "Start", &mut [x, y], place, " m");
                busy |= turning;
            }
            Item::Box(i) => {
                let Some(b) = scene.boxes.get_mut(i) else {
                    return;
                };
                let turning = turn(ui, "Turn", &mut b.yaw, 360.0);
                let turning = turn(ui, "Tilt", &mut b.pitch, 360.0) | turning;
                let [x, y, z] = &mut b.pos;
                row(ui, "Centre", &mut [x, y, z], place.clone(), " m");
                let (height, stands) = (b.size[2], on_floor(b.pos[2], b.size[2]));
                let [l, w, h] = &mut b.size;
                row(ui, "Size", &mut [l, w, h], 0.02..=100.0, " m");
                if stands && b.size[2] != height {
                    b.pos[2] = b.size[2] / 2.0;
                }
                surface(ui, &mut b.surface);
                metal(ui, &mut b.metal);
                busy |= turning | name(ui, &mut b.name);
                let target = (&mut b.walk_to, &mut b.speed);
                busy |= motion(ui, b.pos, &mut b.mass, target);
            }
            Item::Cylinder(i) => {
                let Some(c) = scene.cylinders.get_mut(i) else {
                    return;
                };
                let [x, y, z] = &mut c.pos;
                row(ui, "Centre", &mut [x, y, z], place.clone(), " m");
                let (height, stands) = (c.height, on_floor(c.pos[2], c.height));
                row(ui, "Radius", &mut [&mut c.radius], 0.02..=50.0, " m");
                row(ui, "Height", &mut [&mut c.height], 0.02..=100.0, " m");
                if stands && c.height != height {
                    c.pos[2] = c.height / 2.0;
                }
                person(ui, &mut c.person);
                surface(ui, &mut c.surface);
                metal(ui, &mut c.metal);
                busy |= name(ui, &mut c.name);
                let target = (&mut c.walk_to, &mut c.speed);
                busy |= motion(ui, c.pos, &mut c.mass, target);
            }
            Item::Place(i) => {
                let Some(p) = scene.places.get_mut(i) else {
                    return;
                };
                let [x, y, z] = &mut p.at;
                row(ui, "At", &mut [x, y], place, " m");
                row(ui, "Height", &mut [z], 0.0..=50.0, " m");
                faces(ui, &mut p.heading);
                if let Some(heading) = &mut p.heading {
                    busy |= turn(ui, "Way", heading, 180.0);
                }
                busy |= label(ui, &mut p.name);
            }
            Item::Zone(i) => {
                let Some(z) = scene.zones.get_mut(i) else {
                    return;
                };
                let [x, y] = &mut z.at;
                row(ui, "Centre", &mut [x, y], place, " m");
                let [l, w] = &mut z.size;
                row(ui, "Size", &mut [l, w], 0.1..=200.0, " m");
                keep_out(ui, &mut z.keep_out);
                busy |= label(ui, &mut z.name);
            }
            Item::Robot(i) => {
                let Some(r) = scene.robots.get_mut(i) else {
                    return;
                };
                ui.label("Robot").on_hover_text(ROBOT);
                ui.label(r.name.as_str());
                ui.weak(r.file.as_str());
                ui.end_row();
                let [x, y, yaw] = &mut r.start;
                let turning = turn(ui, "Turn", yaw, 360.0);
                row(ui, "Start", &mut [x, y], place, " m");
                busy |= turning;
            }
            Item::Thing(kind, i) => busy |= super::things::fields(ui, scene, kind, i, angles),
            Item::Gas(i) => busy |= super::air::gas(ui, scene, i),
            Item::Sound(i) => busy |= super::air::sound(ui, scene, i),
        }
    });
    if item != Item::Start {
        gone = ui.button("Remove").clicked();
    }
    (busy, gone)
}

/// What the scene's other robots are.
const ROBOT: &str = "Another robot in the scene, by the name that programs call it, \
                     and the robot it is. Drag it to where it starts; R turns it.";

/// The name that programs, missions and test suites call a place or a zone
/// by. Returns whether it is being typed.
fn label(ui: &mut egui::Ui, name: &mut String) -> bool {
    let hint = "What programs, missions and test suites call it, such as Loading station.";
    ui.label("Name").on_hover_text(hint);
    let field = ui.add(egui::TextEdit::singleline(name).desired_width(120.0));
    text_menu::menu(&field, true);
    ui.end_row();
    field.has_focus()
}

/// Whether the robot is to face a set way at a place.
fn faces(ui: &mut egui::Ui, heading: &mut Option<f32>) {
    let hint = "0° is along x, 90° along y. Without it, the robot stops there facing \
                any way. An arm's tool always points down.";
    ui.label("Faces").on_hover_text(hint);
    let mut set = heading.is_some();
    if ui.checkbox(&mut set, "a set way").changed() {
        *heading = set.then_some(0.0);
    }
    ui.end_row();
}

/// Whether the robot plans its way around a zone.
fn keep_out(ui: &mut egui::Ui, keep_out: &mut bool) {
    let hint = "The robot plans its way around it, in the simulation and on a real robot. \
                Without it, the zone is a mark for test suites to check.";
    ui.label("Robots").on_hover_text(hint);
    ui.checkbox(keep_out, "keep out");
    ui.end_row();
}

/// A person instead of a cylinder.
fn person(ui: &mut egui::Ui, person: &mut bool) {
    let hint = "Legs, arms and a head, as tall as the cylinder, for the view and the sensors. \
                Its colour is the shirt's. A person who walks swings them.";
    ui.label("Shape").on_hover_text(hint);
    ui.checkbox(person, "A person");
    ui.end_row();
}

/// Whether a magnet can take it.
fn metal(ui: &mut egui::Ui, metal: &mut bool) {
    ui.label("Metal")
        .on_hover_text("A magnet on an arm can take it.");
    ui.checkbox(metal, "");
    ui.end_row();
}

/// How lasers and depth cameras see it.
fn surface(ui: &mut egui::Ui, surface: &mut Surface) {
    let hint = "Glass: lasers and depth cameras see through it. \
                Dark: they get nothing back from it, as from black or shiny things.";
    ui.label("Surface").on_hover_text(hint);
    egui::ComboBox::from_id_salt("surface")
        .selected_text(surface.name())
        .show_ui(ui, |ui| {
            for s in Surface::ALL {
                ui.selectable_value(surface, s, s.name());
            }
        });
    ui.end_row();
}

/// What a simulated camera recognizes it as. Returns whether it is being typed.
fn name(ui: &mut egui::Ui, name: &mut Option<String>) -> bool {
    let hint = "What a simulated camera recognizes it as, such as crate or person. \
                Empty: it is not recognized.";
    ui.label("Name").on_hover_text(hint);
    let mut text = name.clone().unwrap_or_default();
    let field = ui.add(egui::TextEdit::singleline(&mut text).desired_width(120.0));
    text_menu::menu(&field, true);
    if field.changed() {
        *name = (!text.trim().is_empty()).then_some(text);
    }
    ui.end_row();
    field.has_focus()
}

/// Things on the floor stay on it when they grow.
fn on_floor(centre: f32, height: f32) -> bool {
    (centre - height / 2.0).abs() < 1e-3
}

const MOTION: &str = "Fixed: it never moves. Loose: it can be pushed, and picked up by arms. \
                      Walks: it goes back and forth.";
const WALKS: &str = "It goes back and forth between where it is and this x and y, in metres, \
                     at this speed.";
const MASS: &str = "How heavy it is. Heavy things are harder to push.";

/// Whether it stands still, can be pushed, or walks.
fn motion(
    ui: &mut egui::Ui,
    pos: [f32; 3],
    mass: &mut Option<f32>,
    (walk_to, speed): (&mut Option<[f32; 2]>, &mut f32),
) -> bool {
    let mut busy = false;
    ui.label("It").on_hover_text(MOTION);
    let (fixed, loose, walks) = (
        mass.is_none() && walk_to.is_none(),
        mass.is_some() && walk_to.is_none(),
        walk_to.is_some(),
    );
    if ui.selectable_label(fixed, "is fixed").clicked() {
        (*mass, *walk_to) = (None, None);
    }
    if ui.selectable_label(loose, "is loose").clicked() && !loose {
        (*mass, *walk_to) = (Some(8.0), None);
    }
    if ui.selectable_label(walks, "walks").clicked() && !walks {
        (*mass, *walk_to) = (None, Some([pos[0] + 2.0, pos[1]]));
    }
    ui.end_row();
    if let Some([x, y]) = walk_to {
        ui.label("Walks to").on_hover_text(WALKS);
        busy |= number(ui, x, -200.0..=200.0, " m");
        busy |= number(ui, y, -200.0..=200.0, " m");
        busy |= number(ui, speed, 0.05..=5.0, " m/s");
        ui.end_row();
    } else if let Some(m) = mass {
        ui.label("Mass").on_hover_text(MASS);
        busy |= number(ui, m, 0.01..=10_000.0, " kg");
        ui.end_row();
    }
    busy
}

const WATER: &str = "Water over the whole floor, this high: boats float on it, and drift with \
                     its current, along x and y. Walls and other things still stop them.";
const WIND: &str = "Wind of this speed, blowing the way that the angle says: 0 along x, 90 \
                    along y. Gusts, from 0 to 1, make it come and go. It pushes drones and \
                    boats.";

/// Whether the scene has water, how high, and its current. Returns whether
/// a value is still changing.
pub fn water(ui: &mut egui::Ui, scene: &mut Scene) -> bool {
    let mut on = scene.water.is_some();
    ui.label("Water").on_hover_text(WATER);
    if ui.checkbox(&mut on, "").changed() {
        scene.water = on.then_some(Water {
            level: 0.4,
            current: [0.0; 2],
        });
        return false;
    }
    let Some(w) = &mut scene.water else {
        return false;
    };
    let mut busy = number(ui, &mut w.level, 0.0..=10.0, " m");
    ui.label("current");
    let [x, y] = &mut w.current;
    busy |= number(ui, x, -5.0..=5.0, " m/s");
    busy |= number(ui, y, -5.0..=5.0, " m/s");
    busy
}

/// Whether the scene has wind, how strong, which way and how gusty, with
/// the angle in the chosen unit. Returns whether a value is still changing.
pub fn wind(ui: &mut egui::Ui, scene: &mut Scene, angles: Angles) -> bool {
    let mut on = scene.wind.is_some();
    ui.label("Wind").on_hover_text(WIND);
    if ui.checkbox(&mut on, "").changed() {
        scene.wind = on.then_some(Wind {
            speed: 3.0,
            direction: 0.0,
            gusts: 0.3,
        });
        return false;
    }
    let Some(w) = &mut scene.wind else {
        return false;
    };
    let mut busy = number(ui, &mut w.speed, 0.0..=30.0, " m/s");
    ui.label("towards");
    busy |= angle(ui, &mut w.direction, 180.0, angles);
    ui.label("gusts");
    busy |= number(ui, &mut w.gusts, 0.0..=1.0, "");
    busy
}

const TERRAIN: &str = "Hills over the floor: how far they reach along x and y, and how many \
                       heights they have along each. A greyscale PNG picture can give the \
                       heights: black is low, white as high as you say. Robots tilt with the \
                       ground, and keep off ground steeper than their robot file's \
                       max_slope, 20° unless it says otherwise.";
const PICTURE: &str = "A greyscale PNG picture of the heights, seen from above, with its top \
                       at the far end of y: its name in the scenes folder, or its whole path. \
                       Use reads it; with no name, the heights stay as they are.";
/// The most heights along each side that the editor offers.
const MOST_CELLS: usize = 256;

/// Whether the scene has hills, `[terrain]`: how far they reach, how many
/// heights they have, and a picture of them, which a name finds in the
/// scenes folder of `data`. Returns whether a value is still changing.
pub fn terrain(ui: &mut egui::Ui, scene: &mut Scene, data: &Path) -> bool {
    let mut on = scene.terrain.is_some();
    ui.label("Hills").on_hover_text(TERRAIN);
    if ui.checkbox(&mut on, "").changed() {
        let floor = scene.floor;
        scene.terrain = on.then(|| gentle_hill(floor));
        return false;
    }
    let [fx, fy] = scene.floor;
    let Some(t) = &mut scene.terrain else {
        return false;
    };
    ui.label("size");
    let [x, y] = &mut t.size;
    let mut busy = number(ui, x, 1.0..=fx.max(1.0), " m");
    busy |= number(ui, y, 1.0..=fy.max(1.0), " m");
    ui.label("heights");
    let mut cells = t.cells;
    for n in &mut cells {
        let shown = ui.add(egui::DragValue::new(n).range(2..=MOST_CELLS).speed(0.1));
        busy |= shown.dragged() || shown.has_focus();
    }
    if cells != t.cells {
        t.resize(cells);
    }
    busy | picture(ui, t, data)
}

/// The picture that gives the hills' heights, and how high its white is.
/// Returns whether a value is still changing.
fn picture(ui: &mut egui::Ui, t: &mut Terrain, data: &Path) -> bool {
    ui.label("picture").on_hover_text(PICTURE);
    let id = ui.id().with("terrain picture");
    let (typed, why) = (id.with("typed"), id.with("why"));
    // What is typed, until Use, or else the picture's file.
    let kept: Option<String> = ui.data(|d| d.get_temp(typed));
    let file = || t.image.as_ref().map(|p| p.display().to_string());
    let mut text = kept.or_else(file).unwrap_or_default();
    let field = egui::TextEdit::singleline(&mut text)
        .hint_text("hills.png")
        .desired_width(140.0);
    let field = ui.add(field);
    text_menu::menu(&field, true);
    let mut busy = field.has_focus();
    if field.changed() {
        ui.data_mut(|d| d.insert_temp(typed, text.clone()));
    }
    let entered = field.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
    if ui.button("Use").clicked() || entered {
        let failed = use_picture(t, text.trim(), &data.join("scenes")).err();
        ui.data_mut(|d| {
            d.remove::<String>(typed);
            match failed {
                Some(e) => {
                    d.insert_temp(why, format!("{e:#}"));
                }
                None => d.remove::<String>(why),
            }
        });
    }
    if t.image.is_some() {
        ui.label("white")
            .on_hover_text("How high white is in the picture.");
        let before = t.height;
        busy |= number(ui, &mut t.height, 0.0..=HIGHEST, " m");
        if t.height != before && before > 0.0 {
            let more = t.height / before;
            t.heights.iter_mut().for_each(|h| *h *= more);
        } else if t.height != before {
            // From nothing: the picture is read again.
            let _ = t.read_picture(&data.join("scenes"));
        }
    }
    if let Some(failed) = ui.data(|d| d.get_temp::<String>(why)) {
        ui.colored_label(crate::theme::red(), failed);
    }
    busy
}

/// Reads the picture called `name`, in `folder` unless it is a whole path,
/// into `t`'s heights, with as many heights as it has pixels. With no name,
/// `t` lets go of its picture and keeps its heights.
fn use_picture(t: &mut Terrain, name: &str, folder: &Path) -> anyhow::Result<()> {
    if name.is_empty() {
        t.image = None;
        return Ok(());
    }
    let mut next = Terrain {
        size: t.size,
        cells: [0, 0],
        heights: Vec::new(),
        image: Some(PathBuf::from(name)),
        height: t.height,
        color: t.color,
    };
    next.read_picture(folder)?;
    *t = next;
    Ok(())
}

/// The hills that the editor starts with: one gentle hill, about 9° at its
/// steepest, over most of a floor of `floor` metres.
fn gentle_hill(floor: [f32; 2]) -> Terrain {
    const N: usize = 21;
    let size = floor.map(|f| f * 0.8);
    let top = size[0].min(size[1]) * 0.05;
    let mut heights = Vec::with_capacity(N * N);
    for j in 0..N {
        for i in 0..N {
            // From -1 to 1 across.
            let u = i as f32 / (N - 1) as f32 * 2.0 - 1.0;
            let v = j as f32 / (N - 1) as f32 * 2.0 - 1.0;
            let near = (1.0 - (u * u + v * v)).max(0.0);
            heights.push(top * near * near);
        }
    }
    Terrain {
        size,
        cells: [N, N],
        heights,
        image: None,
        height: 1.0,
        color: None,
    }
}
