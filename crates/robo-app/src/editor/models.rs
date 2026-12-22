//! 3D models in the scene, such as machines and parts from a CAD program:
//! adding them from a file, and placing them.

use super::Editor;
use super::fields::number;
use anyhow::{bail, ensure};
use bevy::prelude::*;
use bevy_egui::egui;
use egui::RichText;
use robo_sim::Scene;
use robo_sim::scene::{MeshItem, Surface};
use std::path::{Component, Path, PathBuf};

/// The files that can be read.
const READ: [&str; 3] = ["stl", "obj", "dae"];
/// The files of CAD programs, which have to be saved as one of those first.
const CAD: [&str; 7] = ["step", "stp", "iges", "igs", "sldprt", "f3d", "fcstd"];

const FORMATS: &str = "STL, OBJ or DAE files. From a CAD program, such as SolidWorks, Fusion, \
                       Onshape, Inventor, or FreeCAD, save or export the part or assembly as \
                       STL. The file is copied next to the scenes, so that the scene keeps it. \
                       OBJ and DAE files keep their colours: an OBJ file's are in the .mtl file \
                       next to it.";
const XYZ: &str = "x, y and height, in metres";
const UP: &str = "Tick this if it lies on its side: many OBJ and DAE files, and some CAD \
                  programs, such as SolidWorks, have y up, not z.";
const UNITS_HINT: &str = "STL files do not say their units. Choose the one it was drawn in, so \
                          that its size is right.";
const ON_ITS_SIDE: &str = "If it lies on its side, open it in the list below and tick \
                           \"Its up is y\".";

/// How CAD programs save a part or an assembly as STL.
const EXPORT: [(&str, &str); 5] = [
    ("SolidWorks", "File > Save As, and choose STL"),
    (
        "Fusion",
        "right-click the body > Save As Mesh, and choose STL",
    ),
    ("Onshape", "right-click the part > Export, and choose STL"),
    ("FreeCAD", "select the part > File > Export, and choose STL"),
    ("Inventor", "File > Export > CAD Format, and choose STL"),
];

/// Units that models are drawn in, and how long one is in metres.
const UNITS: [(f32, &str); 4] = [
    (1.0, "metres"),
    (0.01, "centimetres"),
    (0.001, "millimetres"),
    (0.0254, "inches"),
];

/// Whether this file is a 3D model, or a CAD file that has to be saved as
/// one.
pub fn is_model(file: &Path) -> bool {
    let ext = extension(file);
    READ.contains(&ext.as_str()) || CAD.contains(&ext.as_str())
}

fn extension(file: &Path) -> String {
    let ext = (file.extension()).map(|e| e.to_string_lossy().to_lowercase());
    ext.unwrap_or_default()
}

/// The lowest and the highest corner of a box around a model, as its file
/// has it, turned up but not scaled. Loading takes a while, so it is kept.
fn bounds(editor: &mut Editor, m: &MeshItem) -> Option<([f32; 3], [f32; 3])> {
    let key = (m.file.clone(), m.y_up);
    if let Some(known) = editor.sizes.get(&key) {
        return Some(*known);
    }
    let plain = MeshItem {
        scale: 1.0,
        ..m.clone()
    };
    let found = plain.bounds().ok()?;
    editor.sizes.insert(key, found);
    Some(found)
}

/// The middle of the model's box, in the scene.
fn middle(m: &MeshItem, (low, high): ([f32; 3], [f32; 3])) -> Vec2 {
    let inside = Vec2::new(low[0] + high[0], low[1] + high[1]) * m.scale / 2.0;
    Vec2::new(m.pos[0], m.pos[1]) + Vec2::from_angle(m.yaw).rotate(inside)
}

/// Puts the model's middle at `at`, and its bottom on the floor.
fn stand(m: &mut MeshItem, (low, high): ([f32; 3], [f32; 3]), at: Vec2) {
    let inside = Vec2::new(low[0] + high[0], low[1] + high[1]) * m.scale / 2.0;
    let to = at - Vec2::from_angle(m.yaw).rotate(inside);
    m.pos = [to.x, to.y, -low[2] * m.scale];
}

/// Adds the model in `file` to the scene, with its middle at `at` and its
/// bottom on the floor. It is copied into `folder`. Models larger than 10
/// units are taken to be in millimetres, as CAD programs draw parts.
fn import(
    editor: &mut Editor,
    scene: &mut Scene,
    file: &Path,
    folder: &Path,
    at: Vec2,
) -> anyhow::Result<String> {
    let ext = extension(file);
    if CAD.contains(&ext.as_str()) {
        bail!("{ext} files cannot be read: save the part as STL in its CAD program, and add that");
    }
    ensure!(
        READ.contains(&ext.as_str()),
        "only STL, OBJ and DAE files can be added"
    );
    ensure!(file.is_file(), "there is no file {}", file.display());
    std::fs::create_dir_all(folder)?;
    let Some(name) = file.file_name() else {
        bail!("the file has no name");
    };
    let copy = folder.join(name);
    if std::path::absolute(file)? != std::path::absolute(&copy)?
        && let Err(e) = std::fs::copy(file, &copy)
    {
        bail!("cannot copy {}: {e}", file.display());
    }
    let missing = match ext.as_str() {
        "obj" => copy_colors(file, folder)?,
        _ => Vec::new(),
    };
    let mut model = MeshItem {
        file: copy,
        pos: [0.0; 3],
        yaw: 0.0,
        scale: 1.0,
        surface: Surface::Plain,
        color: None,
        y_up: false,
    };
    let Some(found) = bounds(editor, &model) else {
        bail!("the file has no shape that can be read");
    };
    let (low, high) = found;
    let largest = (0..3).map(|i| high[i] - low[i]).fold(0.0, f32::max);
    if largest > 10.0 {
        model.scale = 0.001;
    }
    stand(&mut model, found, at);
    scene.meshes.push(model);
    let name = name.to_string_lossy();
    let mut done = format!("Added {name}. Check its units and which way is up, below.");
    if !missing.is_empty() {
        let files = missing.join(", ");
        done += &format!(" It stays grey: its colours, {files}, are not next to it.");
    }
    Ok(done)
}

/// Copies the .mtl files that an OBJ file takes its colours from into
/// `folder`, next to its copy. Returns those that are missing.
fn copy_colors(file: &Path, folder: &Path) -> anyhow::Result<Vec<String>> {
    let bytes = std::fs::read(file)?;
    let text = String::from_utf8_lossy(&bytes);
    let from = file.parent().unwrap_or(Path::new("."));
    let mut missing = Vec::new();
    for name in color_files(&text) {
        let (source, copy) = (from.join(name), folder.join(name));
        if !source.is_file() {
            missing.push(name.to_owned());
        } else if std::path::absolute(&source)? != std::path::absolute(&copy)? {
            if let Some(inside) = copy.parent() {
                std::fs::create_dir_all(inside)?;
            }
            if let Err(e) = std::fs::copy(&source, &copy) {
                bail!("cannot copy {}: {e}", source.display());
            }
        }
    }
    Ok(missing)
}

/// The .mtl files that an OBJ file names for its colours. Only those
/// next to it or in a folder beside it count.
fn color_files(obj: &str) -> Vec<&str> {
    obj.lines()
        .filter_map(|line| line.trim().strip_prefix("mtllib "))
        .map(str::trim)
        .filter(|name| !name.is_empty())
        .filter(|name| is_inside(name))
        .collect()
}

/// Whether a file that another names is in its folder, or in one inside it.
fn is_inside(name: &str) -> bool {
    let mut parts = Path::new(name).components();
    parts.all(|c| matches!(c, Component::Normal(_)))
}

/// The scene's 3D models, each with where it stands, and adding more.
/// Returns whether a value is still changing.
pub fn models(
    ui: &mut egui::Ui,
    scene: &mut Scene,
    editor: &mut Editor,
    folder: &Path,
    at: Vec2,
) -> bool {
    let mut busy = false;
    let mut add = editor.dropped.take();
    // Scene > Add a 3D model brought the user here.
    let find = std::mem::take(&mut editor.find_models);
    let title = RichText::new("3D models").strong();
    ui.label(title).on_hover_text(FORMATS);
    ui.horizontal(|ui| {
        let field = egui::TextEdit::singleline(&mut editor.model_file)
            .hint_text("the model's file")
            .desired_width(180.0);
        let field = ui.add(field).on_hover_text(FORMATS);
        if find {
            field.request_focus();
            field.scroll_to_me(Some(egui::Align::Center));
        }
        let path = editor.model_file.trim().trim_matches('"').to_owned();
        let button = ui.add_enabled(!path.is_empty(), egui::Button::new("Add"));
        if button.clicked() {
            add = Some(PathBuf::from(path));
        }
    });
    ui.weak("Or drop the file on the window. CAD files: save them as STL first.");
    egui::CollapsingHeader::new("From a CAD program")
        .open(find.then_some(true))
        .show(ui, |ui| {
            ui.label("Save the part or assembly as STL, then add that file:");
            for (program, how) in EXPORT {
                ui.label(format!("• {program}: {how}."));
            }
            ui.weak(UNITS_HINT);
            ui.weak(ON_ITS_SIDE);
        });
    if let Some(file) = add {
        editor.message = match import(editor, scene, &file, folder, at) {
            Ok(done) => {
                editor.model_file.clear();
                done
            }
            Err(e) => format!("The model was not added: {e:#}"),
        };
    }
    let mut gone = None;
    for i in 0..scene.meshes.len() {
        let m = scene.meshes[i].clone();
        let name = m.file.file_name().unwrap_or_default().to_string_lossy();
        let found = bounds(editor, &m);
        let m = &mut scene.meshes[i];
        egui::CollapsingHeader::new(name.as_ref())
            .id_salt(("model", i))
            .show(ui, |ui| {
                let (changing, again) = model(ui, m, found, i);
                busy |= changing;
                // Its size or what is up changed: it stays where it was.
                if let Some(again) = again
                    && let Some(now) = bounds(editor, m)
                {
                    stand(m, now, again);
                }
                if ui.small_button("Remove").clicked() {
                    gone = Some(i);
                }
            });
    }
    if let Some(i) = gone {
        scene.meshes.remove(i);
    }
    busy
}

/// One model's settings. Returns whether a value is still changing, and,
/// when its size or what is up changed, where its middle is to stay.
fn model(
    ui: &mut egui::Ui,
    m: &mut MeshItem,
    found: Option<([f32; 3], [f32; 3])>,
    i: usize,
) -> (bool, Option<Vec2>) {
    let (mut busy, mut again) = (false, None);
    let keep = found.map(|f| middle(m, f));
    if let Some((low, high)) = found {
        let [x, y, z] = [0, 1, 2].map(|k| (high[k] - low[k]) * m.scale);
        ui.weak(format!("{x:.2} × {y:.2} × {z:.2} m"));
    }
    egui::Grid::new(("model fields", i)).show(ui, |ui| {
        ui.label("Position").on_hover_text(XYZ);
        ui.horizontal(|ui| {
            let [x, y, z] = &mut m.pos;
            busy |= number(ui, x, -200.0..=200.0, " m");
            busy |= number(ui, y, -200.0..=200.0, " m");
            busy |= number(ui, z, -50.0..=50.0, " m");
        });
        ui.end_row();
        ui.label("Turn");
        let mut degrees = m.yaw.to_degrees().round();
        let turn = egui::DragValue::new(&mut degrees)
            .range(-180.0..=180.0)
            .suffix("°");
        let turned = ui.add(turn);
        busy |= turned.dragged() || turned.has_focus();
        if turned.changed() {
            m.yaw = degrees.to_radians();
        }
        ui.end_row();
        ui.label("Units").on_hover_text(UNITS_HINT);
        let now = UNITS.iter().find(|u| (u.0 - m.scale).abs() < 1e-6);
        let shown = now.map_or_else(|| format!("× {}", m.scale), |u| u.1.to_owned());
        egui::ComboBox::from_id_salt(("units", i))
            .selected_text(shown)
            .show_ui(ui, |ui| {
                for (scale, name) in UNITS {
                    let chosen = now.is_some_and(|u| u.1 == name);
                    if ui.selectable_label(chosen, name).clicked() {
                        m.scale = scale;
                        again = keep;
                    }
                }
            });
        ui.end_row();
        ui.label("Up");
        let up = ui.checkbox(&mut m.y_up, "Its up is y");
        if up.on_hover_text(UP).changed() {
            again = keep;
        }
        ui.end_row();
        ui.label("Surface");
        egui::ComboBox::from_id_salt(("model surface", i))
            .selected_text(m.surface.name())
            .show_ui(ui, |ui| {
                for s in Surface::ALL {
                    ui.selectable_value(&mut m.surface, s, s.name());
                }
            });
        ui.end_row();
    });
    (busy, again)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn obj_files_name_the_files_of_their_colours() {
        let obj = "# a part\nmtllib part.mtl\nv 0 0 0\n  mtllib colours/more.mtl \nmtllib\n";
        assert_eq!(color_files(obj), ["part.mtl", "colours/more.mtl"]);
    }

    #[test]
    fn colour_files_outside_the_model_folder_are_left_out() {
        let obj = "mtllib ../other.mtl\nmtllib /etc/colours.mtl\nmtllib good.mtl\n";
        assert_eq!(color_files(obj), ["good.mtl"]);
    }
}
