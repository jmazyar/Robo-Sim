//! A right-click menu for text boxes: undo, redo, cut, copy, paste and select
//! all. What is chosen is done in the next frame, as the keys would do it,
//! while the box has the focus again.

use bevy_egui::egui;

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

/// Where the choice waits for the next frame.
fn key(id: egui::Id) -> egui::Id {
    id.with("text menu")
}

/// Shows the menu on a right click on the text box `id`. `editable` is false
/// for a box that can only be read: it offers copy and select all only.
pub fn menu(response: &egui::Response, id: egui::Id, editable: bool) {
    let ctx = response.ctx.clone();
    let state = egui::TextEdit::load_state(&ctx, id);
    let range = state.and_then(|s| s.cursor.char_range());
    let selected = range.is_some_and(|r| r.primary != r.secondary);
    response.context_menu(|ui| {
        let mut chosen = None;
        let items = [
            (Edit::Undo, "Undo", "Ctrl+Z", editable),
            (Edit::Redo, "Redo", "Ctrl+Y", editable),
            (Edit::Cut, "Cut", "Ctrl+X", editable && selected),
            (Edit::Copy, "Copy", "Ctrl+C", selected),
            (Edit::Paste, "Paste", "Ctrl+V", editable),
            (Edit::SelectAll, "Select all", "Ctrl+A", true),
        ];
        for (edit, label, keys, enabled) in items {
            if matches!(edit, Edit::Cut | Edit::SelectAll) {
                ui.separator();
            }
            let button = egui::Button::new(label).shortcut_text(keys);
            if ui.add_enabled(enabled, button).clicked() {
                chosen = Some(edit);
                ui.close();
            }
        }
        if let Some(edit) = chosen {
            ctx.data_mut(|d| d.insert_temp(key(id), edit));
            ctx.memory_mut(|m| m.request_focus(id));
            ctx.request_repaint();
        }
    });
}

/// Whether the menu asks to paste into the box `id`, so that the clipboard is
/// read only then.
pub fn wants_paste(ctx: &egui::Context, id: egui::Id) -> bool {
    ctx.data(|d| d.get_temp(key(id))) == Some(Edit::Paste)
}

/// Before the text box `id` is shown: does what was chosen in its menu, with
/// `pasted`, the clipboard's text, for Paste.
pub fn apply(ctx: &egui::Context, id: egui::Id, pasted: Option<String>) {
    let Some(edit) = ctx.data_mut(|d| d.remove_temp::<Edit>(key(id))) else {
        return;
    };
    let event = match edit {
        Edit::Copy => egui::Event::Copy,
        Edit::Cut => egui::Event::Cut,
        Edit::Paste => match pasted {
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

    #[test]
    fn a_choice_waits_for_the_box_and_is_done_once() {
        let ctx = egui::Context::default();
        let id = egui::Id::new("code");
        ctx.data_mut(|d| d.insert_temp(key(id), Edit::Paste));
        assert!(wants_paste(&ctx, id));
        apply(&ctx, id, Some("print(1)".into()));
        assert!(!wants_paste(&ctx, id));
        let pasted = egui::Event::Paste("print(1)".into());
        assert!(ctx.input(|i| i.events.contains(&pasted)));
    }

    #[test]
    fn undo_is_the_command_key_and_z() {
        let egui::Event::Key { key, modifiers, .. } = command_key(egui::Key::Z) else {
            panic!("not a key");
        };
        assert_eq!((key, modifiers), (egui::Key::Z, egui::Modifiers::COMMAND));
    }
}
