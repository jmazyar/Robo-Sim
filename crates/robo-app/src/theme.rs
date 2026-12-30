//! The styles of the panels, and the colours of text that read well on all of
//! them.

use crate::library::Theme;
use bevy_egui::egui;
use egui::{Color32, Stroke, Visuals};
use std::sync::atomic::{AtomicU8, Ordering};

/// The kind of panel the style draws: one of the three below.
static TONE: AtomicU8 = AtomicU8::new(DARK);
const DARK: u8 = 0;
const LIGHT: u8 = 1;
/// Dark, with brighter text and lines.
const CONTRAST: u8 = 2;

/// The colours that a style changes in egui's own dark or light look.
struct Palette {
    panel: Color32,
    window: Color32,
    /// Behind fields and plots.
    extreme: Color32,
    /// Every other row of tables.
    faint: Color32,
    /// Buttons, at rest, under the pointer and pressed.
    inactive: Color32,
    hovered: Color32,
    active: Color32,
    selection: Color32,
    /// Text on the selection.
    selected_text: Color32,
    link: Color32,
    /// Borders and lines between parts.
    line: Color32,
}

const BLUE_DARK: Palette = Palette {
    panel: rgb(24, 30, 42),
    window: rgb(28, 35, 48),
    extreme: rgb(12, 16, 24),
    faint: rgb(32, 40, 54),
    inactive: rgb(44, 56, 76),
    hovered: rgb(58, 74, 100),
    active: rgb(70, 90, 124),
    selection: rgb(30, 90, 160),
    selected_text: rgb(220, 235, 255),
    link: rgb(110, 180, 255),
    line: rgb(60, 74, 98),
};

const BLUE_LIGHT: Palette = Palette {
    panel: rgb(232, 239, 248),
    window: rgb(240, 245, 252),
    extreme: rgb(255, 255, 255),
    faint: rgb(222, 231, 244),
    inactive: rgb(210, 222, 240),
    hovered: rgb(192, 208, 232),
    active: rgb(165, 188, 224),
    selection: rgb(150, 195, 245),
    selected_text: rgb(0, 50, 110),
    link: rgb(0, 90, 190),
    line: rgb(170, 186, 210),
};

const GREEN_DARK: Palette = Palette {
    panel: rgb(24, 34, 28),
    window: rgb(28, 40, 32),
    extreme: rgb(12, 20, 15),
    faint: rgb(32, 46, 37),
    inactive: rgb(44, 64, 50),
    hovered: rgb(58, 84, 66),
    active: rgb(70, 100, 80),
    selection: rgb(30, 110, 70),
    selected_text: rgb(220, 255, 230),
    link: rgb(110, 210, 150),
    line: rgb(60, 84, 68),
};

/// Cream, like old paper.
const WARM_LIGHT: Palette = Palette {
    panel: rgb(245, 238, 222),
    window: rgb(250, 244, 230),
    extreme: rgb(255, 252, 244),
    faint: rgb(236, 227, 207),
    inactive: rgb(228, 216, 192),
    hovered: rgb(216, 202, 174),
    active: rgb(196, 178, 146),
    selection: rgb(230, 190, 130),
    selected_text: rgb(80, 40, 0),
    link: rgb(150, 70, 20),
    line: rgb(196, 180, 150),
};

const HIGH_CONTRAST: Palette = Palette {
    panel: rgb(0, 0, 0),
    window: rgb(10, 10, 10),
    extreme: rgb(0, 0, 0),
    faint: rgb(22, 22, 22),
    inactive: rgb(40, 40, 40),
    hovered: rgb(70, 70, 70),
    active: rgb(100, 100, 100),
    selection: rgb(0, 90, 200),
    selected_text: Color32::WHITE,
    link: rgb(120, 200, 255),
    line: rgb(200, 200, 200),
};

impl Theme {
    /// Every style, in the order the settings show them.
    pub const ALL: [Theme; 7] = [
        Theme::Dark,
        Theme::Light,
        Theme::BlueDark,
        Theme::BlueLight,
        Theme::GreenDark,
        Theme::WarmLight,
        Theme::HighContrast,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Theme::Dark => "Dark",
            Theme::Light => "Light",
            Theme::BlueDark => "Blue dark",
            Theme::BlueLight => "Blue light",
            Theme::GreenDark => "Green dark",
            Theme::WarmLight => "Warm light",
            Theme::HighContrast => "High contrast",
        }
    }

    /// What the style is good for, in a few words.
    pub fn hint(self) -> &'static str {
        match self {
            Theme::Dark => "Grey panels, easy on the eyes",
            Theme::Light => "White panels, for bright rooms",
            Theme::BlueDark => "Deep blue panels",
            Theme::BlueLight => "Pale blue panels",
            Theme::GreenDark => "Dark green panels",
            Theme::WarmLight => "Cream panels, soft like paper",
            Theme::HighContrast => "Black panels and white text, the easiest to read",
        }
    }

    /// The panels are light, so text on them is dark.
    pub fn is_light(self) -> bool {
        match self {
            Theme::Light | Theme::BlueLight | Theme::WarmLight => true,
            Theme::Dark | Theme::BlueDark | Theme::GreenDark | Theme::HighContrast => false,
        }
    }

    /// The panel colour and the selection colour, for a small sample.
    pub fn swatch(self) -> (Color32, Color32) {
        let visuals = self.visuals();
        (visuals.panel_fill, visuals.selection.bg_fill)
    }

    fn visuals(self) -> Visuals {
        match self {
            Theme::Dark => Visuals::dark(),
            Theme::Light => Visuals::light(),
            Theme::BlueDark => tinted(Visuals::dark(), &BLUE_DARK),
            Theme::BlueLight => tinted(Visuals::light(), &BLUE_LIGHT),
            Theme::GreenDark => tinted(Visuals::dark(), &GREEN_DARK),
            Theme::WarmLight => tinted(Visuals::light(), &WARM_LIGHT),
            Theme::HighContrast => high_contrast(tinted(Visuals::dark(), &HIGH_CONTRAST)),
        }
    }
}

/// egui's own dark or light look, in the colours of the palette.
fn tinted(mut visuals: Visuals, palette: &Palette) -> Visuals {
    visuals.panel_fill = palette.panel;
    visuals.window_fill = palette.window;
    visuals.extreme_bg_color = palette.extreme;
    visuals.faint_bg_color = palette.faint;
    visuals.code_bg_color = palette.inactive;
    visuals.hyperlink_color = palette.link;
    visuals.selection.bg_fill = palette.selection;
    visuals.selection.stroke.color = palette.selected_text;
    visuals.window_stroke.color = palette.line;
    let widgets = &mut visuals.widgets;
    widgets.noninteractive.bg_fill = palette.window;
    widgets.noninteractive.weak_bg_fill = palette.window;
    widgets.noninteractive.bg_stroke.color = palette.line;
    widgets.inactive.bg_fill = palette.inactive;
    widgets.inactive.weak_bg_fill = palette.inactive;
    widgets.hovered.bg_fill = palette.hovered;
    widgets.hovered.weak_bg_fill = palette.hovered;
    widgets.active.bg_fill = palette.active;
    widgets.active.weak_bg_fill = palette.active;
    widgets.open.bg_fill = palette.window;
    widgets.open.weak_bg_fill = palette.inactive;
    visuals
}

/// White text, and a border round every button.
fn high_contrast(mut visuals: Visuals) -> Visuals {
    let widgets = &mut visuals.widgets;
    widgets.noninteractive.fg_stroke.color = Color32::from_gray(235);
    widgets.inactive.fg_stroke.color = Color32::WHITE;
    widgets.inactive.bg_stroke = Stroke::new(1.0, Color32::from_gray(170));
    widgets.hovered.fg_stroke.color = Color32::WHITE;
    widgets.hovered.bg_stroke = Stroke::new(1.5, Color32::WHITE);
    widgets.active.fg_stroke.color = Color32::WHITE;
    widgets.open.fg_stroke.color = Color32::WHITE;
    visuals
}

/// Called at start and when the style is changed, never every frame.
pub fn set_theme(ctx: &egui::Context, theme: Theme) {
    let tone = match theme {
        Theme::HighContrast => CONTRAST,
        _ if theme.is_light() => LIGHT,
        _ => DARK,
    };
    TONE.store(tone, Ordering::Relaxed);
    let visuals = theme.visuals();
    // egui keeps a style for dark and one for light: the spacing set on the
    // one in use goes along to the other.
    let spacing = ctx.global_style().spacing.clone();
    let base = if theme.is_light() {
        egui::Theme::Light
    } else {
        egui::Theme::Dark
    };
    ctx.set_theme(base);
    ctx.global_style_mut(|style| {
        style.spacing = spacing;
        style.visuals = visuals;
    });
}

/// `dark` on the dark panels, and `light` on the light ones, so that both can
/// be read.
pub fn themed(dark: Color32, light: Color32) -> Color32 {
    if TONE.load(Ordering::Relaxed) == LIGHT {
        light
    } else {
        dark
    }
}

/// Like `themed`, with a brighter colour still for high contrast.
fn accent(dark: Color32, light: Color32, contrast: Color32) -> Color32 {
    match TONE.load(Ordering::Relaxed) {
        LIGHT => light,
        CONTRAST => contrast,
        _ => dark,
    }
}

pub const fn rgb(r: u8, g: u8, b: u8) -> Color32 {
    Color32::from_rgb(r, g, b)
}

pub fn green() -> Color32 {
    accent(rgb(120, 220, 140), rgb(25, 130, 55), rgb(140, 255, 160))
}

pub fn orange() -> Color32 {
    accent(rgb(255, 180, 90), rgb(170, 85, 0), rgb(255, 200, 110))
}

pub fn red() -> Color32 {
    accent(rgb(255, 120, 110), rgb(190, 35, 25), rgb(255, 140, 130))
}

pub fn blue() -> Color32 {
    accent(rgb(120, 180, 255), rgb(30, 95, 195), rgb(150, 200, 255))
}

#[cfg(test)]
mod tests {
    use crate::library::{Settings, Theme};

    fn theme_of(text: &str) -> Theme {
        let settings: Settings = toml::from_str(text).unwrap();
        settings.theme
    }

    #[test]
    fn styles_load_by_name() {
        assert_eq!(theme_of("theme = \"dark\""), Theme::Dark);
        assert_eq!(theme_of("theme = \"light\""), Theme::Light);
        assert_eq!(theme_of("theme = \"blue_dark\""), Theme::BlueDark);
        assert_eq!(theme_of("theme = \"high_contrast\""), Theme::HighContrast);
        // A style from a newer version.
        assert_eq!(theme_of("theme = \"purple\""), Theme::Dark);
    }

    #[test]
    fn every_style_saves_and_loads() {
        for theme in Theme::ALL {
            let settings = Settings {
                theme,
                ..Settings::default()
            };
            let text = toml::to_string(&settings).unwrap();
            assert_eq!(theme_of(&text), theme);
        }
    }
}
