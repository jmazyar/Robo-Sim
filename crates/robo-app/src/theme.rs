//! The light or dark theme, and the colours of text that read well on both.

use crate::library::Theme;
use bevy_egui::egui;
use egui::Color32;
use std::sync::atomic::{AtomicBool, Ordering};

/// The panel is drawn light instead of dark.
static LIGHT: AtomicBool = AtomicBool::new(false);

pub fn set_theme(ctx: &egui::Context, theme: Theme) {
    LIGHT.store(theme == Theme::Light, Ordering::Relaxed);
    ctx.set_theme(match theme {
        Theme::Dark => egui::Theme::Dark,
        Theme::Light => egui::Theme::Light,
    });
}

/// `dark` on the dark panel, and `light` on the light one, so that both can
/// be read.
pub fn themed(dark: Color32, light: Color32) -> Color32 {
    let light_panel = LIGHT.load(Ordering::Relaxed);
    if light_panel { light } else { dark }
}

pub const fn rgb(r: u8, g: u8, b: u8) -> Color32 {
    Color32::from_rgb(r, g, b)
}

pub fn green() -> Color32 {
    themed(rgb(120, 220, 140), rgb(25, 135, 60))
}

pub fn orange() -> Color32 {
    themed(rgb(255, 180, 90), rgb(190, 100, 0))
}

pub fn red() -> Color32 {
    themed(rgb(255, 120, 110), rgb(200, 40, 30))
}

pub fn blue() -> Color32 {
    themed(rgb(120, 180, 255), rgb(30, 100, 200))
}
