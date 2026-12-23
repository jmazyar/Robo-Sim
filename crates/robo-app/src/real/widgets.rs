//! Small pieces that the guiding windows share: numbered steps, checks, and
//! pictures.

use crate::theme::{blue, green, orange, red};
use bevy_egui::egui;
use egui::RichText;
use robo_link::Picture;
use std::sync::Arc;

/// A heading with a mark that says whether the step is done.
pub(crate) fn step(ui: &mut egui::Ui, number: u32, title: &str, done: bool) {
    ui.add_space(4.0);
    ui.horizontal(|ui| {
        let (mark, color) = if done {
            ("✔".to_owned(), green())
        } else {
            (number.to_string(), blue())
        };
        ui.label(RichText::new(mark).strong().size(16.0).color(color));
        ui.label(RichText::new(title).strong().size(16.0));
    });
}

/// One thing to check, with its result.
pub(crate) fn check(ui: &mut egui::Ui, good: Option<bool>, text: impl Into<String>) {
    let (mark, color) = match good {
        Some(true) => ("✔", green()),
        Some(false) => ("✖", red()),
        None => ("…", orange()),
    };
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new(mark).color(color).strong());
        ui.label(text.into());
    });
}

/// A picture as a texture that egui shows. It is sent to the graphics card
/// again only when another picture comes.
#[derive(Default)]
pub(crate) struct PictureView(Option<(egui::TextureHandle, Arc<Picture>)>);

impl PictureView {
    /// The texture that shows `picture`, made or brought up to date first.
    pub(crate) fn show(
        &mut self,
        ctx: &egui::Context,
        name: &str,
        picture: &Arc<Picture>,
    ) -> &egui::TextureHandle {
        let options = egui::TextureOptions::LINEAR;
        let image = || {
            let size = [picture.width, picture.height];
            egui::ColorImage::from_rgba_unmultiplied(size, &picture.rgba)
        };
        let fresh = || (ctx.load_texture(name, image(), options), picture.clone());
        let (texture, shown) = self.0.get_or_insert_with(fresh);
        if !Arc::ptr_eq(shown, picture) {
            texture.set(image(), options);
            *shown = picture.clone();
        }
        texture
    }
}
