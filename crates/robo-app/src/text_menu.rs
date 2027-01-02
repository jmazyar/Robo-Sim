//! A right-click menu for text boxes: undo, redo, cut, copy, paste and select
//! all. What is chosen is done at the start of the next frame, as the keys
//! would do it, while the box has the focus again. One box at a time can have
//! a choice waiting, so `apply` needs to know no box by name.

use bevy::prelude::*;
use bevy_egui::{EguiClipboard, EguiContexts, egui};

/// What was chosen in the menu.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Edit {
    Undo,
    Redo,
    Cut,
    Copy,
    Paste,
    SelectAll,
}

/// Where the choice waits for the next frame, with the box it is for.
fn waiting() -> egui::Id {
    egui::Id::new("text menu")
}

/// Shows the menu on a right click on a text box, given what showing the box
/// returned. `editable` is false for a box that can only be read: it offers
/// copy and select all only.
pub fn menu(response: &egui::Response, editable: bool) {
    show(response, editable, true);
}

/// The menu of a box for a secret, such as a key: it pastes, but neither
/// copies nor cuts, so that the key does not land in the clipboard.
pub fn secret(response: &egui::Response) {
    show(response, true, false);
}

/// Where a box's selection waits while a right click opens its menu.
fn kept() -> egui::Id {
    egui::Id::new("text menu selection")
}

type Selection = (egui::Id, egui::text::CCursorRange);

fn show(response: &egui::Response, editable: bool, copies: bool) {
    let id = response.id;
    keep_selection(&response.ctx, id);
    response.context_menu(|ui| {
        let ctx = ui.ctx().clone();
        let state = egui::TextEdit::load_state(&ctx, id);
        let range = state.and_then(|s| s.cursor.char_range());
        let selected = copies && range.is_some_and(|r| r.primary != r.secondary);
        let mut chosen = None;
        let items = [
            (Edit::Undo, "Undo", ctrl!("Z"), editable),
            (Edit::Redo, "Redo", ctrl!("Y"), editable),
            (Edit::Cut, "Cut", ctrl!("X"), editable && selected),
            (Edit::Copy, "Copy", ctrl!("C"), selected),
            (Edit::Paste, "Paste", ctrl!("V"), editable),
            (Edit::SelectAll, "Select all", ctrl!("A"), true),
        ];
        for (edit, label, keys, enabled) in items {
            if matches!(edit, Edit::Cut | Edit::SelectAll) {
                ui.separator();
            }
            let button = egui::Button::new(label).shortcut_text(keys);
            // No reason needed: greyed out as in every app's text menu.
            if ui.add_enabled(enabled, button).clicked() {
                chosen = Some(edit);
                ui.close();
            }
        }
        if let Some(edit) = chosen {
            ctx.data_mut(|d| d.insert_temp(waiting(), (id, edit)));
            ctx.memory_mut(|m| m.request_focus(id));
            ctx.request_repaint();
        }
    });
}

/// A system, before the windows are drawn: does what was chosen in a text
/// box's menu. The clipboard is read only for Paste.
pub fn apply(mut contexts: EguiContexts, mut clipboard: ResMut<EguiClipboard>) -> Result {
    let ctx = contexts.ctx_mut()?;
    take(ctx, || clipboard.get_text());
    note_selection(ctx);
    Ok(())
}

/// A text box puts its cursor where any mouse button is pressed, so that a
/// right click would lose what is selected before the menu could copy it.
/// When a right click starts, the selection of the box with the focus is
/// noted, for `keep_selection` to give back once the box was drawn.
fn note_selection(ctx: &egui::Context) {
    let pressed = ctx.input(|i| i.pointer.secondary_pressed());
    let focused = ctx.memory(|m| m.focused()).filter(|_| pressed);
    let noted = focused.and_then(|id| {
        let range = egui::TextEdit::load_state(ctx, id)?.cursor.char_range()?;
        Some((id, range))
    });
    ctx.data_mut(|d| match noted {
        Some(noted) => {
            d.insert_temp::<Selection>(kept(), noted);
        }
        None => d.remove::<Selection>(kept()),
    });
}

/// Gives the box `id` back the selection it had when a right click started.
fn keep_selection(ctx: &egui::Context, id: egui::Id) {
    let Some((at, range)) = ctx.data(|d| d.get_temp::<Selection>(kept())) else {
        return;
    };
    if at != id || range.primary == range.secondary {
        return;
    }
    ctx.data_mut(|d| d.remove::<Selection>(kept()));
    if let Some(mut state) = egui::TextEdit::load_state(ctx, id) {
        state.cursor.set_char_range(Some(range));
        state.store(ctx, id);
    }
}

/// Does what waits, if anything, with `pasted` giving the clipboard's text.
fn take(ctx: &egui::Context, pasted: impl FnOnce() -> Option<String>) {
    let Some((id, edit)) = take_waiting(ctx) else {
        return;
    };
    let event = match edit {
        Edit::Copy => egui::Event::Copy,
        Edit::Cut => egui::Event::Cut,
        Edit::Paste => match pasted() {
            Some(text) => egui::Event::Paste(text),
            None => return,
        },
        Edit::Undo => command_key(egui::Key::Z),
        Edit::Redo => command_key(egui::Key::Y),
        Edit::SelectAll => command_key(egui::Key::A),
    };
    ctx.memory_mut(|m| m.request_focus(id));
    ctx.input_mut(|i| i.events.push(event));
}

/// What waits, taken away so that it is done once.
fn take_waiting(ctx: &egui::Context) -> Option<(egui::Id, Edit)> {
    ctx.data_mut(|d| {
        let found = d.get_temp(waiting());
        d.remove::<(egui::Id, Edit)>(waiting());
        found
    })
}

/// Ctrl and `key`, or Cmd and `key` on macOS.
fn command_key(key: egui::Key) -> egui::Event {
    egui::Event::Key {
        key,
        physical_key: Some(key),
        pressed: true,
        repeat: false,
        modifiers: egui::Modifiers::COMMAND,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use egui::text::{CCursor, CCursorRange};
    use std::path::{Path, PathBuf};

    /// How a text box is shown.
    const BOXES: [&str; 4] = [
        "TextEdit::singleline",
        "TextEdit::multiline",
        "text_edit_singleline",
        "text_edit_multiline",
    ];

    /// How many lines from where a box is made its menu is looked for.
    const NEAR: usize = 25;

    /// Every Rust file under `folder`, and under the folders in it.
    fn rust_files(folder: &Path) -> Vec<PathBuf> {
        let mut found = Vec::new();
        for entry in std::fs::read_dir(folder).into_iter().flatten().flatten() {
            let path = entry.path();
            if path.is_dir() {
                found.extend(rust_files(&path));
            } else if path.extension().is_some_and(|e| e == "rs") {
                found.push(path);
            }
        }
        found
    }

    /// Every text box of the app has the right-click menu, new ones too:
    /// what showing it returned goes to `menu`, or to `secret`, a few lines
    /// after the box is made.
    #[test]
    fn every_text_box_has_the_menu() {
        let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
        let files = rust_files(&src);
        assert!(files.len() > 50, "{}", src.display());
        let mut missing = Vec::new();
        for file in files.iter().filter(|f| !f.ends_with("text_menu.rs")) {
            let text = std::fs::read_to_string(file).unwrap_or_default();
            let lines: Vec<&str> = text.lines().collect();
            for (n, line) in lines.iter().enumerate() {
                let code = line.trim_start();
                if code.starts_with("//") || !BOXES.iter().any(|b| code.contains(b)) {
                    continue;
                }
                let after = &lines[n..lines.len().min(n + NEAR)];
                if !after.iter().any(|l| l.contains("text_menu::")) {
                    missing.push(format!("{}:{}", file.display(), n + 1));
                }
            }
        }
        assert!(missing.is_empty(), "no menu: {missing:?}");
    }

    #[test]
    fn a_choice_waits_for_the_box_and_is_done_once() {
        let ctx = egui::Context::default();
        let id = egui::Id::new("code");
        ctx.data_mut(|d| d.insert_temp(waiting(), (id, Edit::Paste)));
        take(&ctx, || Some("print(1)".into()));
        let pasted = egui::Event::Paste("print(1)".into());
        assert!(ctx.input(|i| i.events.contains(&pasted)));
        // Done once: the clipboard is not read again.
        take(&ctx, || panic!("read the clipboard again"));
    }

    #[test]
    fn a_right_click_keeps_the_selection() {
        let ctx = egui::Context::default();
        let id = egui::Id::new("code");
        let mut state = egui::TextEdit::load_state(&ctx, id).unwrap_or_default();
        let all = CCursorRange::two(CCursor::new(0usize), CCursor::new(5usize));
        let noted: Selection = (id, all);
        ctx.data_mut(|d| d.insert_temp(kept(), noted));
        // The right click put the cursor where it was pressed.
        let pressed_at = CCursorRange::one(all.primary);
        state.cursor.set_char_range(Some(pressed_at));
        state.store(&ctx, id);
        keep_selection(&ctx, id);
        let now = egui::TextEdit::load_state(&ctx, id).and_then(|s| s.cursor.char_range());
        assert_eq!(now, Some(all));
    }

    #[test]
    fn undo_is_the_command_key_and_z() {
        let egui::Event::Key { key, modifiers, .. } = command_key(egui::Key::Z) else {
            panic!("not a key");
        };
        assert_eq!((key, modifiers), (egui::Key::Z, egui::Modifiers::COMMAND));
    }
}
