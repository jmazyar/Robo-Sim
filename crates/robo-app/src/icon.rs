//! The app's icon for the taskbar and the window, and before its menus.

use bevy::ecs::system::NonSendMarker;
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy::winit::WINIT_WINDOWS;
use bevy_egui::egui;
use image::imageops::FilterType;

const PNG: &[u8] = include_bytes!("../../../assets/app_icon.png");
/// Pixels of the icon before the menus, for sharp screens too.
const MENU_SIZE: u32 = 36;

/// The icon's pixels as RGBA, `size` pixels wide and high.
fn pixels(size: u32) -> Option<Vec<u8>> {
    let picture = image::load_from_memory(PNG).ok()?.into_rgba8();
    let picture = image::imageops::resize(&picture, size, size, FilterType::Lanczos3);
    Some(picture.into_raw())
}

/// Gives the window the app's icon, as soon as the window exists.
pub fn window_icon(
    primary: Query<Entity, With<PrimaryWindow>>,
    mut done: Local<bool>,
    _main_thread: NonSendMarker,
) {
    let Ok(primary) = primary.single() else {
        return;
    };
    if *done {
        return;
    }
    WINIT_WINDOWS.with_borrow(|windows| {
        let Some(window) = windows.get_window(primary) else {
            return;
        };
        *done = true;
        if let Some(rgba) = pixels(64)
            && let Ok(icon) = winit::window::Icon::from_rgba(rgba, 64, 64)
        {
            window.set_window_icon(Some(icon));
        }
    });
}

/// The icon for egui, made once.
pub fn texture(ctx: &egui::Context) -> Option<egui::TextureHandle> {
    let id = egui::Id::new("app icon");
    if let Some(texture) = ctx.data_mut(|d| d.get_temp::<egui::TextureHandle>(id)) {
        return Some(texture);
    }
    let rgba = pixels(MENU_SIZE)?;
    let image = egui::ColorImage::from_rgba_unmultiplied([MENU_SIZE as usize; 2], &rgba);
    let texture = ctx.load_texture("app icon", image, egui::TextureOptions::LINEAR);
    ctx.data_mut(|d| d.insert_temp(id, texture.clone()));
    Some(texture)
}
