//! Where gases come out and what makes sounds in a scene, and how the scene
//! changes a little each time the simulation starts again.

use super::fields::number;
use crate::text_menu;
use bevy::prelude::Color;
use bevy_egui::egui;
use robo_sim::Scene;
use robo_sim::scene::Randomize;

/// How large the marks of gas and sound sources are, in metres.
pub const MARK: f32 = 0.15;
/// The colour of the marks of gas sources.
pub const GAS: Color = Color::srgb(0.55, 0.9, 0.3);
/// The colour of the marks of sound sources.
pub const SOUND: Color = Color::srgb(0.95, 0.4, 0.9);

pub const SOURCES: &str = "What gas sensors smell and microphones hear. A gas spreads with the \
                           wind; a sound is quieter far away and behind walls. Only the editor \
                           shows them, as small balls.";
const GAS_TIP: &str = "Where a gas comes out, such as CO2 from a leak. Gas sensors of the same \
                       kind smell it.";
const SOUND_TIP: &str = "What makes a sound, such as an alarm. Microphones hear how loud it is, \
                         and which way.";
const RANDOMIZE: &str = "Changes the scene a little each time the simulation starts: other \
                         colours, other light, loose boxes and cylinders a little elsewhere. \
                         What a program learns here then works in other places too.";
const SEED: &str = "The same changes at every start, for the same number.";

/// The numbers of the scene's `i`th gas source, in the fields' grid.
/// Returns whether one is still changing.
pub fn gas(ui: &mut egui::Ui, scene: &mut Scene, i: usize) -> bool {
    let Some(g) = scene.gases.get_mut(i) else {
        return false;
    };
    ui.label("Gas").on_hover_text(GAS_TIP);
    let mut busy = kind(ui, &mut g.kind, "co2");
    ui.end_row();
    busy |= at(ui, &mut g.at);
    ui.label("Rate");
    busy |= number(ui, &mut g.rate, 0.0..=100_000.0, " mg/s");
    ui.end_row();
    busy
}

/// The numbers of the scene's `i`th sound source, in the fields' grid.
/// Returns whether one is still changing.
pub fn sound(ui: &mut egui::Ui, scene: &mut Scene, i: usize) -> bool {
    let Some(s) = scene.sounds.get_mut(i) else {
        return false;
    };
    ui.label("Sound").on_hover_text(SOUND_TIP);
    let mut busy = kind(ui, &mut s.kind, "alarm");
    ui.end_row();
    busy |= at(ui, &mut s.at);
    ui.label("Loudness");
    busy |= number(ui, &mut s.loudness, 0.0..=150.0, " dB");
    ui.end_row();
    busy
}

/// Where a source is, in a row of the fields' grid.
fn at(ui: &mut egui::Ui, at: &mut [f32; 3]) -> bool {
    ui.label("At");
    let [x, y, z] = at;
    let mut busy = number(ui, x, -200.0..=200.0, " m");
    busy |= number(ui, y, -200.0..=200.0, " m");
    busy |= number(ui, z, 0.0..=50.0, " m");
    ui.end_row();
    busy
}

/// What a source is, one word such as co2: `usual` when left empty.
/// Returns whether it is being typed.
fn kind(ui: &mut egui::Ui, kind: &mut String, usual: &str) -> bool {
    let edit = egui::TextEdit::singleline(kind)
        .hint_text(usual)
        .desired_width(120.0);
    let shown = ui.add(edit);
    text_menu::menu(&shown, true);
    kind.retain(|c| c.is_ascii_alphanumeric() || c == '_');
    let typing = shown.has_focus();
    if kind.is_empty() && !typing {
        *kind = usual.to_owned();
    }
    typing
}

/// Whether and how the scene changes at each start. Returns whether a
/// number is still changing.
pub fn randomize(ui: &mut egui::Ui, scene: &mut Scene) -> bool {
    let mut on = scene.randomize.is_some();
    ui.label("Randomize").on_hover_text(RANDOMIZE);
    if ui.checkbox(&mut on, "").changed() {
        scene.randomize = on.then_some(Randomize {
            colours: true,
            light: 0.3,
            positions: 0.2,
            seed: None,
        });
        return false;
    }
    let Some(r) = &mut scene.randomize else {
        return false;
    };
    ui.checkbox(&mut r.colours, "colours");
    ui.label("light");
    let mut busy = number(ui, &mut r.light, 0.0..=1.0, "");
    ui.label("moves");
    busy |= number(ui, &mut r.positions, 0.0..=5.0, " m");
    let mut same = r.seed.is_some();
    let tick = ui.checkbox(&mut same, "same each time");
    if tick.on_hover_text(SEED).changed() {
        r.seed = same.then_some(1);
    }
    if let Some(seed) = &mut r.seed {
        let shown = ui.add(egui::DragValue::new(seed).range(0..=999_999));
        busy |= shown.dragged() || shown.has_focus();
    }
    busy
}
