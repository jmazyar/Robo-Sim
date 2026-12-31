//! The numbers of a selected door, valve, lift or other thing, and the sun.

use super::fields::{angle, number};
use crate::library::Angles;
use crate::text_menu;
use bevy_egui::egui;
use robo_sim::Scene;
use robo_sim::scene::{SceneLight, ThingKind};
use std::ops::RangeInclusive;

/// The things to add, by their buttons, three to a row.
pub const READY_MADE: [(&str, ThingKind); 12] = [
    ("Door", ThingKind::Door),
    ("Drawer", ThingKind::Drawer),
    ("Valve", ThingKind::Valve),
    ("Gauge", ThingKind::Gauge),
    ("Button", ThingKind::Button),
    ("Conveyor", ThingKind::Conveyor),
    ("Lift", ThingKind::Lift),
    ("Stairs", ThingKind::Stairs),
    ("Solid ramp", ThingKind::Ramp),
    ("Trigger", ThingKind::Trigger),
    ("Lamp", ThingKind::Light),
    ("Charging dock", ThingKind::Dock),
];

/// What the things do.
pub const THINGS: &str = "A robot opens a door by pushing it, and presses a button by \
                          touching it. A gauge shows how far a valve is turned, a lift goes \
                          to its next stop when a button calls it, and a trigger zone acts \
                          when a robot goes into it. A charging dock charges, with its power \
                          in watts, the battery of a robot whose middle is on its pad. \
                          Programs and test suites use them by name. Walking robots climb \
                          ramps up to about 20°, but not stairs.";

const SUN: &str = "The sun at this time of day, from 0 to 24 hours: the view and the \
                   cameras are darker in the evening and at night. Without it, it is day \
                   indoors.";
const NAME: &str = "What programs, buttons and test suites call it, such as main door.";
const LATCHED: &str = "It stays shut until a program, a button or a trigger zone opens it, \
                       and locks again when it is shut.";
const SWING: &str = "How far it opens: to the left when more than 0, to the right when less.";
const FOLLOWS: &str = "The valve that it shows: its lowest value while the valve is shut, its \
                       highest when it is open all the way.";
const TOGGLE: &str = "Each press turns it on or off. Without it, it is on while pressed.";
const RAMP: &str = "Wheeled robots drive up gentle slopes. Walking robots climb up to about \
                    20°.";

const PLACE: RangeInclusive<f32> = -200.0..=200.0;
const HIGH: RangeInclusive<f32> = 0.0..=50.0;
const SIZE: RangeInclusive<f32> = 0.02..=50.0;

/// Whether the scene has the sun, and its time of day. Returns whether the
/// time is still changing.
pub fn sun(ui: &mut egui::Ui, scene: &mut Scene) -> bool {
    let k = scene.lights.iter().position(|l| l.sun.is_some());
    let mut on = k.is_some();
    ui.label("Sun").on_hover_text(SUN);
    if ui.checkbox(&mut on, "").changed() {
        match k {
            Some(k) => {
                scene.lights.remove(k);
            }
            None => scene.lights.push(SceneLight {
                sun: Some(12.0),
                at: None,
                color: None,
                power: 1.0,
                range: 8.0,
            }),
        }
        return false;
    }
    let Some(k) = k else {
        return false;
    };
    let Some(hours) = scene.lights[k].sun.as_mut() else {
        return false;
    };
    ui.label("at");
    number(ui, hours, 0.0..=24.0, " h")
}

/// Everything about the `i`th thing of a kind, with angles in the chosen
/// unit. Returns whether a value is still changing.
pub fn fields(
    ui: &mut egui::Ui,
    scene: &mut Scene,
    kind: ThingKind,
    i: usize,
    angles: Angles,
) -> bool {
    let mut busy = false;
    // Its name before, while it is being renamed.
    let mut renamed = None;
    match kind {
        ThingKind::Door => {
            let Some(d) = scene.doors.get_mut(i) else {
                return false;
            };
            busy |= text(ui, &mut d.name, &mut renamed);
            busy |= turn(ui, "Turn", &mut d.yaw, 360.0, angles);
            let [x, y] = &mut d.at;
            busy |= row(ui, "Hinge", &mut [x, y], PLACE, " m");
            let size = &mut [&mut d.width, &mut d.height];
            busy |= row(ui, "Width, height", size, 0.2..=10.0, " m");
            ui.label("Opens by").on_hover_text(SWING);
            busy |= angle(ui, &mut d.swing, 170.0, angles);
            ui.end_row();
            check(ui, ("Latched", LATCHED), "", &mut d.latched);
            check(ui, ("Starts", ""), "open", &mut d.open);
        }
        ThingKind::Drawer => {
            let Some(d) = scene.drawers.get_mut(i) else {
                return false;
            };
            busy |= text(ui, &mut d.name, &mut renamed);
            busy |= turn(ui, "Turn", &mut d.yaw, 360.0, angles);
            let [x, y, z] = &mut d.at;
            busy |= row(ui, "Front", &mut [x, y, z], PLACE, " m");
            let [l, w, h] = &mut d.size;
            busy |= row(ui, "Size", &mut [l, w, h], 0.05..=3.0, " m");
            let depth = d.size[0];
            busy |= row(ui, "Pulls out", &mut [&mut d.travel], 0.01..=depth, " m");
        }
        ThingKind::Valve => {
            let Some(v) = scene.valves.get_mut(i) else {
                return false;
            };
            busy |= text(ui, &mut v.name, &mut renamed);
            busy |= turn(ui, "Turn", &mut v.yaw, 360.0, angles);
            let [x, y, z] = &mut v.at;
            busy |= row(ui, "Centre", &mut [x, y, z], PLACE, " m");
            busy |= row(ui, "Radius", &mut [&mut v.radius], 0.03..=1.0, " m");
            busy |= row(ui, "Turns", &mut [&mut v.turns], 0.1..=100.0, "");
        }
        ThingKind::Gauge => {
            let valves = scene.thing_names(ThingKind::Valve);
            let Some(g) = scene.gauges.get_mut(i) else {
                return false;
            };
            busy |= text(ui, &mut g.name, &mut renamed);
            busy |= turn(ui, "Turn", &mut g.yaw, 360.0, angles);
            let [x, y, z] = &mut g.at;
            busy |= row(ui, "Centre", &mut [x, y, z], PLACE, " m");
            busy |= row(ui, "Radius", &mut [&mut g.radius], 0.03..=1.0, " m");
            let values = &mut [&mut g.min, &mut g.max];
            busy |= row(ui, "From, to", values, -1e6..=1e6, "");
            link(ui, ("Shows", FOLLOWS), &mut g.follows, &valves);
            if g.follows.is_none() {
                busy |= row(ui, "Value", &mut [&mut g.value], -1e6..=1e6, "");
            }
        }
        ThingKind::Button => {
            let deeds = deeds(scene);
            let Some(b) = scene.buttons.get_mut(i) else {
                return false;
            };
            busy |= text(ui, &mut b.name, &mut renamed);
            busy |= turn(ui, "Turn", &mut b.yaw, 360.0, angles);
            let [x, y, z] = &mut b.at;
            busy |= row(ui, "Centre", &mut [x, y, z], PLACE, " m");
            check(ui, ("Switch", TOGGLE), "", &mut b.toggle);
            does(ui, [&mut b.opens, &mut b.starts, &mut b.lift], &deeds);
        }
        ThingKind::Conveyor => {
            let Some(c) = scene.conveyors.get_mut(i) else {
                return false;
            };
            busy |= text(ui, &mut c.name, &mut renamed);
            busy |= turn(ui, "Turn", &mut c.yaw, 360.0, angles);
            let [x, y] = &mut c.at;
            busy |= row(ui, "Centre", &mut [x, y], PLACE, " m");
            let [l, w, h] = &mut c.size;
            busy |= row(ui, "Size", &mut [l, w, h], SIZE, " m");
            busy |= row(ui, "Speed", &mut [&mut c.speed], -5.0..=5.0, " m/s");
            check(ui, ("Runs", ""), "from the start", &mut c.running);
        }
        ThingKind::Lift => {
            let Some(l) = scene.lifts.get_mut(i) else {
                return false;
            };
            busy |= text(ui, &mut l.name, &mut renamed);
            busy |= turn(ui, "Turn", &mut l.yaw, 360.0, angles);
            let [x, y] = &mut l.at;
            busy |= row(ui, "Centre", &mut [x, y], PLACE, " m");
            let [length, width] = &mut l.size;
            busy |= row(ui, "Size", &mut [length, width], 0.3..=20.0, " m");
            busy |= row(ui, "Speed", &mut [&mut l.speed], 0.05..=5.0, " m/s");
            let mut stops: Vec<&mut f32> = l.stops.iter_mut().collect();
            busy |= row(ui, "Stops", &mut stops, HIGH, " m");
            ui.label("");
            ui.horizontal(|ui| {
                if l.stops.len() < 8 && ui.button("Add a stop").clicked() {
                    let top = l.stops.last().copied().unwrap_or(0.0);
                    l.stops.push((top + 3.0).min(50.0));
                }
                if l.stops.len() > 1 && ui.button("Remove the top one").clicked() {
                    l.stops.truncate(l.stops.len() - 1);
                }
            });
            ui.end_row();
        }
        ThingKind::Stairs => {
            let Some(s) = scene.stairs.get_mut(i) else {
                return false;
            };
            busy |= turn(ui, "Way up", &mut s.yaw, 360.0, angles);
            let [x, y] = &mut s.at;
            busy |= row(ui, "Foot", &mut [x, y], PLACE, " m");
            let mut steps = s.steps as f32;
            busy |= row(ui, "Steps", &mut [&mut steps], 1.0..=100.0, "");
            s.steps = steps.round().clamp(1.0, 100.0) as u32;
            let step = &mut [&mut s.rise, &mut s.run];
            busy |= row(ui, "Rise, depth", step, 0.05..=1.0, " m");
            busy |= row(ui, "Width", &mut [&mut s.width], 0.2..=20.0, " m");
        }
        ThingKind::Ramp => {
            let Some(r) = scene.ramps.get_mut(i) else {
                return false;
            };
            busy |= turn(ui, "Way up", &mut r.yaw, 360.0, angles);
            let [x, y] = &mut r.at;
            busy |= row(ui, "Foot", &mut [x, y], PLACE, " m");
            let size = &mut [&mut r.length, &mut r.width, &mut r.height];
            busy |= row(ui, "Length, width, height", size, SIZE, " m");
            let slope = r.height.atan2(r.length).to_degrees();
            ui.label("Slope").on_hover_text(RAMP);
            ui.label(format!("{:.0}{}", angles.show(slope.into()), angles.unit()));
            ui.end_row();
        }
        ThingKind::Trigger => {
            let deeds = deeds(scene);
            let Some(t) = scene.triggers.get_mut(i) else {
                return false;
            };
            busy |= text(ui, &mut t.name, &mut renamed);
            let [x, y] = &mut t.at;
            busy |= row(ui, "Centre", &mut [x, y], PLACE, " m");
            let [l, w] = &mut t.size;
            busy |= row(ui, "Size", &mut [l, w], 0.1..=200.0, " m");
            does(ui, [&mut t.opens, &mut t.starts, &mut t.lift], &deeds);
        }
        ThingKind::Dock => {
            let Some(d) = scene.docks.get_mut(i) else {
                return false;
            };
            busy |= text(ui, &mut d.name, &mut renamed);
            busy |= turn(ui, "Faces", &mut d.yaw, 360.0, angles);
            let [x, y] = &mut d.at;
            busy |= row(ui, "Centre", &mut [x, y], PLACE, " m");
            let [l, w] = &mut d.size;
            busy |= row(ui, "Length, width", &mut [l, w], 0.2..=10.0, " m");
            busy |= row(ui, "Power", &mut [&mut d.power], 1.0..=5000.0, " W");
        }
        ThingKind::Light => {
            let Some(l) = scene.lights.get_mut(i) else {
                return false;
            };
            if let Some([x, y, z]) = &mut l.at {
                busy |= row(ui, "Lamp at", &mut [x, y, z], PLACE, " m");
                busy |= row(ui, "Power", &mut [&mut l.power], 0.0..=10.0, "");
                busy |= row(ui, "Reach", &mut [&mut l.range], 0.5..=100.0, " m");
            }
        }
    }
    if let Some(old) = renamed {
        rename(scene, kind, i, &old);
    }
    busy
}

/// After the `i`th thing of a kind was renamed from `old`, the buttons and
/// trigger zones that open, start or call it, and the gauges that show it,
/// name it anew. Not while another thing of the kind is still called `old`.
fn rename(scene: &mut Scene, kind: ThingKind, i: usize, old: &str) {
    let new = match kind {
        ThingKind::Door => scene.doors.get(i).map(|d| d.name.clone()),
        ThingKind::Conveyor => scene.conveyors.get(i).map(|c| c.name.clone()),
        ThingKind::Lift => scene.lifts.get(i).map(|l| l.name.clone()),
        ThingKind::Valve => scene.valves.get(i).map(|v| v.name.clone()),
        _ => None,
    };
    let Some(new) = new else {
        return;
    };
    if scene.thing_names(kind).iter().any(|n| n == old) {
        return;
    }
    let swap = |named: &mut Option<String>| {
        if named.as_deref() == Some(old) {
            *named = Some(new.clone());
        }
    };
    match kind {
        ThingKind::Door => {
            scene.buttons.iter_mut().for_each(|b| swap(&mut b.opens));
            scene.triggers.iter_mut().for_each(|t| swap(&mut t.opens));
        }
        ThingKind::Conveyor => {
            scene.buttons.iter_mut().for_each(|b| swap(&mut b.starts));
            scene.triggers.iter_mut().for_each(|t| swap(&mut t.starts));
        }
        ThingKind::Lift => {
            scene.buttons.iter_mut().for_each(|b| swap(&mut b.lift));
            scene.triggers.iter_mut().for_each(|t| swap(&mut t.lift));
        }
        _ => scene.gauges.iter_mut().for_each(|g| swap(&mut g.follows)),
    }
}

/// A row of numbers. Returns whether one is still changing.
fn row(
    ui: &mut egui::Ui,
    name: &str,
    values: &mut [&mut f32],
    range: RangeInclusive<f32>,
    unit: &str,
) -> bool {
    ui.label(name);
    let mut busy = false;
    for v in values {
        busy |= number(ui, v, range.clone(), unit);
    }
    ui.end_row();
    busy
}

/// An angle in a row of its own. Returns whether it is still changing.
fn turn(ui: &mut egui::Ui, name: &str, degrees: &mut f32, limit: f32, angles: Angles) -> bool {
    ui.label(name);
    let busy = angle(ui, degrees, limit, angles);
    ui.end_row();
    busy
}

/// The name that programs call it by. Returns whether it is being typed;
/// when it changed, `renamed` gets the name before.
fn text(ui: &mut egui::Ui, name: &mut String, renamed: &mut Option<String>) -> bool {
    ui.label("Name").on_hover_text(NAME);
    let before = name.clone();
    let field = ui.add(egui::TextEdit::singleline(name).desired_width(120.0));
    text_menu::menu(&field, true);
    ui.end_row();
    if *name != before {
        *renamed = Some(before);
    }
    field.has_focus()
}

/// A yes or no, with its row's name and what that means.
fn check(ui: &mut egui::Ui, (name, hint): (&str, &str), text: &str, value: &mut bool) {
    ui.label(name).on_hover_text(hint);
    ui.checkbox(value, text);
    ui.end_row();
}

/// What a button or a trigger zone does: the door that it opens, the
/// conveyor that it starts and the lift that it calls.
fn does(ui: &mut egui::Ui, chosen: [&mut Option<String>; 3], names: &[Vec<String>; 3]) {
    let rows = [
        ("Opens", "The door that it opens"),
        ("Starts", "The conveyor that it starts"),
        ("Calls", "The lift that it sends to its next stop"),
    ];
    for ((what, chosen), names) in rows.into_iter().zip(chosen).zip(names) {
        link(ui, what, chosen, names);
    }
}

/// The names of the doors, conveyors and lifts that a button or a trigger
/// zone can name.
fn deeds(scene: &Scene) -> [Vec<String>; 3] {
    let kinds = [ThingKind::Door, ThingKind::Conveyor, ThingKind::Lift];
    kinds.map(|k| scene.thing_names(k))
}

/// One of the scene's things, or none, by its name.
fn link(
    ui: &mut egui::Ui,
    (name, hint): (&str, &str),
    chosen: &mut Option<String>,
    names: &[String],
) {
    ui.label(name).on_hover_text(hint);
    let shown = chosen.clone().unwrap_or_else(|| "none".to_owned());
    egui::ComboBox::from_id_salt(name)
        .selected_text(shown)
        .show_ui(ui, |ui| {
            ui.selectable_value(chosen, None, "none");
            for n in names {
                ui.selectable_value(chosen, Some(n.clone()), n.as_str());
            }
        });
    ui.end_row();
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A button opens the door by its name, also after the door is renamed;
    /// not while another door still has the old name.
    #[test]
    fn a_renamed_door_is_still_opened_by_its_button() {
        let text = "name = \"Hall\"\nfloor = [10.0, 10.0]\n";
        let mut scene = Scene::parse(text).unwrap();
        let door = scene.add_thing(ThingKind::Door, [1.0, 0.0]);
        let button = scene.add_thing(ThingKind::Button, [2.0, 0.0]);
        let old = scene.doors[door].name.clone();
        scene.buttons[button].opens = Some(old.clone());
        scene.doors[door].name = "Main door".into();
        rename(&mut scene, ThingKind::Door, door, &old);
        assert_eq!(scene.buttons[button].opens.as_deref(), Some("Main door"));

        let other = scene.add_thing(ThingKind::Door, [3.0, 0.0]);
        scene.doors[other].name = "Main door".into();
        scene.doors[door].name = "Back door".into();
        rename(&mut scene, ThingKind::Door, door, "Main door");
        assert_eq!(scene.buttons[button].opens.as_deref(), Some("Main door"));
    }
}
