//! 3D models in the scene, such as machines and parts from a CAD program:
//! adding them from a file, and placing them.

use super::Editor;
use super::fields::number;
use anyhow::{Context as _, bail, ensure};
use bevy::prelude::*;
use bevy_egui::egui;
use egui::RichText;
use robo_sim::Scene;
use robo_sim::scene::{MeshItem, Surface};
use std::path::{Component, Path, PathBuf};

/// The files that can be read.
pub(super) const READ: [&str; 3] = ["stl", "obj", "dae"];
/// The files of CAD programs, which have to be saved as one of those first.
pub(super) const CAD: [&str; 7] = ["step", "stp", "iges", "igs", "sldprt", "f3d", "fcstd"];

const FORMATS: &str = "STL, OBJ or DAE files. From a CAD program, such as SolidWorks, Fusion, \
                       Onshape, Inventor, or FreeCAD, save or export the part or assembly as \
                       STL. The file is copied next to the scenes, so that the scene keeps it. \
                       OBJ and DAE files keep their colours: an OBJ file's are in the .mtl file \
                       next to it.";
const XYZ: &str = "x, y and height, in metres";
const UP: &str = "Tick this if it lies on its side: many OBJ and DAE files, and some CAD \
                  programs, such as SolidWorks, have y up, not z.";
pub(super) const UNITS_HINT: &str = "STL files do not say their units. Choose the one it was \
                                     drawn in, so that its size is right.";
pub(super) const ON_ITS_SIDE: &str = "If the side view shows it lying on its side, choose the \
                                      other way up.";
const BROWSE: &str = "Choose a model's file step by step: find it, check its size, and place it.";

/// How CAD programs save a part or an assembly as STL.
pub(super) const EXPORT: [(&str, &str); 5] = [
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
pub(super) const UNITS: [(f32, &str); 4] = [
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

pub(super) fn extension(file: &Path) -> String {
    let ext = (file.extension()).map(|e| e.to_string_lossy().to_lowercase());
    ext.unwrap_or_default()
}

/// The units a model was most likely drawn in, as metres per unit, from
/// its largest side as its file has it. Up to 10 it is metres. Larger, it
/// is the first of millimetres, centimetres and inches that makes it
/// between 2 cm and 30 m, as CAD programs draw parts in millimetres.
pub(super) fn guess_scale(largest: f32) -> f32 {
    if largest <= 10.0 {
        return 1.0;
    }
    let fits = |scale: &f32| (0.02..=30.0).contains(&(largest * scale));
    let units = [0.001_f32, 0.01, 0.0254];
    units.into_iter().find(fits).unwrap_or(0.001)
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
/// bottom on the floor, in metres per unit `scale`, and with y up if
/// `y_up`. It is copied into `folder`, under a free name if another file of
/// its name is there.
pub(super) fn import(
    editor: &mut Editor,
    scene: &mut Scene,
    file: &Path,
    folder: &Path,
    at: Vec2,
    scale: f32,
    y_up: bool,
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
    // The files copied now, taken away again if it cannot be added.
    let mut made = Vec::new();
    let name = name.to_string_lossy();
    let (copy, missing) = match copy_model(file, &name, folder, &mut made) {
        Ok(copied) => copied,
        Err(e) => {
            take_away(&made);
            return Err(e);
        }
    };
    let mut model = MeshItem {
        file: copy,
        pos: [0.0; 3],
        yaw: 0.0,
        scale,
        surface: Surface::Plain,
        color: None,
        y_up,
    };
    let Some(found) = bounds(editor, &model) else {
        take_away(&made);
        bail!("the file has no shape that can be read");
    };
    let copied = model.file.file_name().unwrap_or_default();
    let name = copied.to_string_lossy();
    let mut done = format!("Added {name}. Its settings are below. Undo or Remove takes it away.");
    if !missing.is_empty() {
        let files = missing.join(", ");
        done += &format!(" It stays grey: its colours, {files}, are not next to it.");
    }
    stand(&mut model, found, at);
    scene.meshes.push(model);
    Ok(done)
}

/// Copies the model in `file` into `folder` as `name`, with an OBJ file's
/// colours. Returns its copy, and the colour files that are missing.
fn copy_model(
    file: &Path,
    name: &str,
    folder: &Path,
    made: &mut Vec<PathBuf>,
) -> anyhow::Result<(PathBuf, Vec<String>)> {
    let read = std::fs::read(file);
    let bytes = read.with_context(|| format!("cannot read {}", file.display()))?;
    let (bytes, missing) = if extension(file) == "obj" {
        let (renamed, missing) = copy_colors(file, &bytes, folder, made)?;
        (renamed.map_or(bytes, String::into_bytes), missing)
    } else {
        (bytes, Vec::new())
    };
    let used = put(&bytes, name, folder, made)?;
    Ok((folder.join(used), missing))
}

/// Copies the .mtl files that an OBJ file takes its colours from into
/// `folder`, next to its copy. Returns the OBJ file's text if a colour file
/// got another name there, and the colour files that are missing.
fn copy_colors(
    file: &Path,
    obj: &[u8],
    folder: &Path,
    made: &mut Vec<PathBuf>,
) -> anyhow::Result<(Option<String>, Vec<String>)> {
    let text = String::from_utf8_lossy(obj);
    let from = file.parent().unwrap_or(Path::new("."));
    let (mut missing, mut renamed) = (Vec::new(), Vec::new());
    for name in color_files(&text) {
        let source = from.join(name);
        if !source.is_file() {
            missing.push(name.to_owned());
            continue;
        }
        let read = std::fs::read(&source);
        let bytes = read.with_context(|| format!("cannot copy {}", source.display()))?;
        let used = put(&bytes, name, folder, made)?;
        if used != name {
            renamed.push((name.to_owned(), used));
        }
    }
    let text = (!renamed.is_empty()).then(|| rename_colors(&text, &renamed));
    Ok((text, missing))
}

/// Writes `bytes` into `folder` as `name`. When another file of that name
/// is there, it takes a free one, such as part-2.stl. A file there with the
/// same bytes is used as it is. Returns the name used, and adds a file it
/// writes to `made`.
fn put(
    bytes: &[u8],
    name: &str,
    folder: &Path,
    made: &mut Vec<PathBuf>,
) -> anyhow::Result<String> {
    let mut n = 1;
    loop {
        let free = numbered(name, n);
        let copy = folder.join(&free);
        if !copy.exists() {
            if let Some(inside) = copy.parent() {
                std::fs::create_dir_all(inside)?;
            }
            let written = std::fs::write(&copy, bytes);
            written.with_context(|| format!("cannot copy {name}"))?;
            made.push(copy);
            return Ok(free);
        }
        if same(&copy, bytes) {
            return Ok(free);
        }
        n += 1;
    }
}

/// Whether the file holds these bytes.
fn same(file: &Path, bytes: &[u8]) -> bool {
    let size = std::fs::metadata(file).map(|m| m.len());
    size.is_ok_and(|s| s == bytes.len() as u64) && std::fs::read(file).is_ok_and(|b| b == bytes)
}

/// The name with a number before its extension, from 2 on: part-2.stl.
fn numbered(name: &str, n: usize) -> String {
    if n == 1 {
        return name.to_owned();
    }
    let start = name.rfind('/').map_or(0, |i| i + 1);
    match name[start..].rfind('.') {
        Some(dot) if dot > 0 => {
            let at = start + dot;
            format!("{}-{n}{}", &name[..at], &name[at..])
        }
        _ => format!("{name}-{n}"),
    }
}

/// An OBJ file's text, with its colour files under their new names.
fn rename_colors(obj: &str, renamed: &[(String, String)]) -> String {
    let mut text = String::with_capacity(obj.len());
    for line in obj.split_inclusive('\n') {
        let name = line.trim().strip_prefix("mtllib ").map(str::trim);
        match renamed.iter().find(|r| Some(r.0.as_str()) == name) {
            Some((_, new)) => {
                let end = &line[line.trim_end().len()..];
                text += &format!("mtllib {new}{end}");
            }
            None => text += line,
        }
    }
    text
}

/// Deletes the files that an import copied, when it failed.
fn take_away(made: &[PathBuf]) {
    for file in made {
        let _ = std::fs::remove_file(file);
    }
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
pub fn models(ui: &mut egui::Ui, scene: &mut Scene, editor: &mut Editor) -> bool {
    let mut busy = false;
    // The wizard has just added one: its settings show.
    let newest = std::mem::take(&mut editor.show_new);
    ui.horizontal(|ui| {
        let title = RichText::new("3D models").strong();
        ui.label(title).on_hover_text(FORMATS);
        if ui.button("Browse…").on_hover_text(BROWSE).clicked() {
            editor.open_wizard();
        }
    });
    ui.weak("Or drop the file on the window. CAD files: save them as STL first.");
    let mut gone = None;
    for i in 0..scene.meshes.len() {
        let m = scene.meshes[i].clone();
        let name = m.file.file_name().unwrap_or_default().to_string_lossy();
        let found = bounds(editor, &m);
        let last = newest && i + 1 == scene.meshes.len();
        let m = &mut scene.meshes[i];
        egui::CollapsingHeader::new(name.as_ref())
            .id_salt(("model", i))
            .open(last.then_some(true))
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
    fn small_models_are_taken_to_be_in_metres() {
        assert_eq!(guess_scale(0.4), 1.0);
        assert_eq!(guess_scale(10.0), 1.0);
    }

    #[test]
    fn large_models_are_taken_to_be_in_millimetres() {
        assert_eq!(guess_scale(50.0), 0.001);
        assert_eq!(guess_scale(2500.0), 0.001);
    }

    #[test]
    fn a_model_too_small_in_millimetres_is_taken_to_be_in_centimetres() {
        assert_eq!(guess_scale(15.0), 0.01);
    }

    #[test]
    fn a_model_too_large_for_any_unit_stays_in_millimetres() {
        assert_eq!(guess_scale(1_000_000.0), 0.001);
    }

    #[test]
    fn obj_files_name_the_files_of_their_colours() {
        let obj = "# a part\nmtllib part.mtl\nv 0 0 0\n  mtllib colours/more.mtl \nmtllib\n";
        assert_eq!(color_files(obj), ["part.mtl", "colours/more.mtl"]);
    }

    #[test]
    fn a_taken_name_gets_a_number_before_its_extension() {
        assert_eq!(numbered("part.stl", 1), "part.stl");
        assert_eq!(numbered("part.stl", 2), "part-2.stl");
        assert_eq!(numbered("colours/more.mtl", 3), "colours/more-3.mtl");
        assert_eq!(numbered("a.b/part", 2), "a.b/part-2");
        assert_eq!(numbered(".hidden", 2), ".hidden-2");
    }

    #[test]
    fn renamed_colour_files_are_named_in_the_obj_file() {
        let obj = "mtllib part.mtl\r\nv 0 0 0\n  mtllib other.mtl\n";
        let renamed = [("part.mtl".to_owned(), "part-2.mtl".to_owned())];
        let want = "mtllib part-2.mtl\r\nv 0 0 0\n  mtllib other.mtl\n";
        assert_eq!(rename_colors(obj, &renamed), want);
    }

    #[test]
    fn a_model_never_replaces_another_of_the_same_name() {
        let at = std::env::temp_dir().join(format!("robo-sim-models-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&at);
        std::fs::create_dir_all(&at).unwrap();
        let mut made = Vec::new();
        let first = put(b"one", "part.stl", &at, &mut made).unwrap();
        let other = put(b"two", "part.stl", &at, &mut made).unwrap();
        let again = put(b"one", "part.stl", &at, &mut made).unwrap();
        let both = put(b"two", "part.stl", &at, &mut made).unwrap();
        let kept = std::fs::read(at.join("part.stl")).unwrap();
        take_away(&made);
        let left = std::fs::read_dir(&at).unwrap().count();
        let _ = std::fs::remove_dir_all(&at);
        let want = ["part.stl", "part-2.stl", "part.stl", "part-2.stl"];
        assert_eq!([first, other, again, both], want);
        assert_eq!(kept, b"one");
        assert_eq!(made.len(), 2);
        assert_eq!(left, 0);
    }

    #[test]
    fn colour_files_outside_the_model_folder_are_left_out() {
        let obj = "mtllib ../other.mtl\nmtllib /etc/colours.mtl\nmtllib good.mtl\n";
        assert_eq!(color_files(obj), ["good.mtl"]);
    }
}
