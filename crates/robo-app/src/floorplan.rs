//! A scene from a floor plan: a picture of a building's plan, such as a PNG
//! or a JPEG, or a page of a PDF, which a Python helper makes a picture of.
//! A length that is known gives its scale, and its dark lines become walls.

use crate::Options;
use crate::helper::{self, Helper};
use crate::panel::Files;
use crate::session::Session;
use crate::theme::{green, orange, red};
use anyhow::{Context, ensure};
use bevy::prelude::Mut;
use bevy_egui::egui;
use image::imageops::FilterType;
use robo_brain::{CELL, GridMap};
use robo_link::Picture;
use robo_msgs::CompressedImage;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// Pictures larger than this, in pixels on a side, are made smaller first.
const LARGEST: usize = 4096;
/// The picture on the screen is at most this large, in pixels on a side.
const SHOWN: usize = 2048;
/// Plans larger than this, in metres on a side, are not looked at for walls:
/// the length typed is surely wrong.
const TOO_LARGE: f64 = 200.0;
/// The share of a cell's pixels that must be dark for a wall.
const SHARE: f32 = 0.25;
/// Room around the place where the robot starts, in cells.
const ROOM: usize = 3;
/// The space for the picture in the window, at 100 %.
const AREA: [f32; 2] = [440.0, 330.0];
/// The colour of the walls found, over the picture.
const TINT: egui::Color32 = egui::Color32::from_rgba_premultiplied(140, 20, 20, 140);
const CLEAR: egui::Color32 = egui::Color32::TRANSPARENT;
const STEPS: [&str; 3] = ["Scale", "Walls", "Start and name"];
/// The package that Robo-Sim's Python reads PDFs with.
const PDF_PACKAGE: &str = "pypdfium2";
const NEEDS_PDF: &str = "To read a PDF, Robo-Sim's Python needs the package pypdfium2. It is \
                         installed once, into Robo-Sim's own Python.";
const READING: &str = "Reading the PDF…";
const INSTALLING: &str = "Wait: Python packages are being installed.";
const MAKE_FIRST: &str = "Give the scene a name, and fix what is wrong above.";
/// How long making a picture of a PDF's page may take.
const PDF_WAIT: Duration = Duration::from_secs(120);
/// Counts the pictures made of PDFs' pages, for their file names.
static PICTURES: AtomicU64 = AtomicU64::new(0);

/// A floor plan's picture in shades of grey, row by row from the top: 0 is
/// black and 255 white.
pub(crate) struct Plan {
    pub width: usize,
    pub height: usize,
    pub grey: Vec<u8>,
    /// Whether the picture was made smaller, as very large ones are.
    pub shrunk: bool,
}

/// Pixels in shades of grey, with how many there are across and down.
type Pixels = ([usize; 2], Vec<u8>);

/// A PDF's page read as a plan, with how many pages the PDF has, or why it
/// cannot be.
type PdfPage = Result<(Plan, usize), String>;

/// Cells across, cells down, and whether each is a wall, row by row from
/// the top.
pub(crate) type Cells = (usize, usize, Vec<bool>);

/// Reads a floor plan's picture, a PNG or a JPEG.
pub(crate) fn read(path: &Path) -> anyhow::Result<Plan> {
    let bytes = std::fs::read(path).with_context(|| format!("cannot read {}", path.display()))?;
    // A JPEG is read as cameras' pictures are, other pictures as PNG.
    let (width, height, rgba) = if bytes.starts_with(&[0xFF, 0xD8]) {
        let jpeg = CompressedImage {
            format: "jpeg".into(),
            data: bytes,
            ..Default::default()
        };
        let picture = Picture::from_compressed(&jpeg);
        let picture = picture.context("this JPEG picture cannot be read")?;
        (picture.width, picture.height, picture.rgba)
    } else {
        let picture = image::load_from_memory(&bytes);
        let picture = picture.context("this picture cannot be read")?;
        let picture = picture.into_rgba8();
        let (w, h) = (picture.width() as usize, picture.height() as usize);
        (w, h, picture.into_raw())
    };
    ensure!(width > 0 && height > 0, "the picture is empty");
    let shrunk = width.max(height) > LARGEST;
    let grey = grey_of(&rgba);
    let ([width, height], grey) = shrink(grey, [width, height], LARGEST);
    Ok(Plan {
        width,
        height,
        grey,
        shrunk,
    })
}

/// Whether `file` is a PDF, by its name.
pub(crate) fn is_pdf(file: &Path) -> bool {
    let ext = file.extension().unwrap_or_default();
    ext.eq_ignore_ascii_case("pdf")
}

/// What the PDF helper is given, to put page `page` of `file`, from 1, as a
/// PNG in `out`.
fn pdf_args(file: &Path, page: usize, out: &Path) -> Vec<String> {
    vec![
        "--page".into(),
        page.to_string(),
        "--out".into(),
        out.display().to_string(),
        "--".into(),
        file.display().to_string(),
    ]
}

/// A new file in a temporary folder for the picture of a PDF's page.
fn page_picture() -> PathBuf {
    let n = PICTURES.fetch_add(1, Ordering::Relaxed);
    let folder = std::env::temp_dir().join(format!("robo-sim-{}", std::process::id()));
    folder.join(format!("floor-plan-page-{n}.png"))
}

/// Deletes the picture of a PDF's page, and its folder once it is empty.
fn remove_picture(file: &Path) {
    let _ = std::fs::remove_file(file);
    if let Some(folder) = file.parent() {
        let _ = std::fs::remove_dir(folder);
    }
}

/// Reads page `page` of the PDF in `file`, from 1, with a helper that runs
/// with Robo-Sim's Python, and tells how many pages it has. Waits until
/// that is done, so it runs in a thread of its own.
fn read_pdf(file: &Path, page: usize, data: &Path) -> PdfPage {
    let out = page_picture();
    let args = pdf_args(file, page, &out);
    let helper = Helper::start("pdf", &args, data);
    let mut helper = helper.map_err(|e| format!("{e:#}"))?;
    let began = Instant::now();
    loop {
        // Before its messages: all that it said is in them once it ended.
        let ended = helper.ended();
        for message in helper.take() {
            if message.head["kind"] == "page" {
                let pages = message.head["pages"].as_u64().unwrap_or(1) as usize;
                let plan = read(&out).map_err(|e| format!("{e:#}"));
                remove_picture(&out);
                return Ok((plan?, pages));
            }
        }
        if ended {
            // Its last error line may come a moment after its output ends.
            std::thread::sleep(Duration::from_millis(100));
            let why = helper.problem();
            remove_picture(&out);
            return Err(why.unwrap_or_default());
        }
        if began.elapsed() > PDF_WAIT {
            remove_picture(&out);
            return Err("making a picture of the page took too long".into());
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

/// Shades of grey of RGBA pixels, on white where they are see-through.
fn grey_of(rgba: &[u8]) -> Vec<u8> {
    let shade = |p: &[u8; 4]| {
        let [r, g, b, a] = p.map(u32::from);
        let light = (299 * r + 587 * g + 114 * b) / 1000;
        ((light * a + 255 * (255 - a)) / 255) as u8
    };
    rgba.as_chunks::<4>().0.iter().map(shade).collect()
}

/// `grey`, `size` pixels across and down, made at most `most` pixels on a
/// side.
fn shrink(grey: Vec<u8>, [w, h]: [usize; 2], most: usize) -> Pixels {
    let side = w.max(h);
    if side <= most {
        return ([w, h], grey);
    }
    let fit = |n: usize| (n * most / side).max(1) as u32;
    let (nw, nh) = (fit(w), fit(h));
    match image::GrayImage::from_raw(w as u32, h as u32, grey) {
        Some(picture) => {
            let small = image::imageops::resize(&picture, nw, nh, FilterType::Triangle);
            ([nw as usize, nh as usize], small.into_raw())
        }
        // Never: the pixels always fill the size.
        None => ([w, h], vec![255; w * h]),
    }
}

/// Metres per pixel, from two points `metres` apart, in pixels. None when
/// they are too close together, or the length is not above 0.
pub(crate) fn metres_per_pixel(a: [f32; 2], b: [f32; 2], metres: f64) -> Option<f64> {
    let pixels = f64::from((b[0] - a[0]).hypot(b[1] - a[1]));
    (pixels >= 1.0 && metres > 0.0).then_some(metres / pixels)
}

/// The walls of `plan`, in cells of `CELL` metres, when a pixel is `mpp`
/// metres. A pixel is dark when it is at least `darkness` darker than white,
/// out of 255, and a cell is a wall when at least `share` of its pixels are
/// dark. There is an even number of cells across and down, so that their
/// edges line up with a map's cells.
pub(crate) fn wall_cells(plan: &Plan, mpp: f64, darkness: u8, share: f32) -> Cells {
    let count = |pixels: usize| {
        let n = (pixels as f64 * mpp / CELL - 1e-9).ceil().max(1.0) as usize;
        n + n % 2
    };
    let (w, h) = (count(plan.width), count(plan.height));
    // The pixels of the nth cell along a side of `pixels` pixels.
    let span = |n: usize, pixels: usize| {
        let from = (n as f64 * CELL / mpp + 1e-9).floor() as usize;
        let to = ((n + 1) as f64 * CELL / mpp - 1e-9).ceil() as usize;
        from.min(pixels)..to.min(pixels)
    };
    let lightest = 255 - darkness;
    let mut cells = vec![false; w * h];
    for row in 0..h {
        let rows = span(row, plan.height);
        for col in 0..w {
            let cols = span(col, plan.width);
            let all = rows.len() * cols.len();
            if all == 0 {
                continue;
            }
            let mut dark = 0;
            for y in rows.clone() {
                let line = &plan.grey[y * plan.width..][cols.clone()];
                dark += line.iter().filter(|g| **g <= lightest).count();
            }
            cells[row * w + col] = dark as f32 >= share * all as f32;
        }
    }
    (w, h, cells)
}

/// Leaves out groups of wall cells, touching at their sides or corners, of
/// fewer than `least` cells: text and symbols on the plan, which are not
/// walls.
pub(crate) fn drop_specks(cells: &mut [bool], w: usize, h: usize, least: usize) {
    let mut seen = vec![false; cells.len()];
    let mut group = Vec::new();
    let mut todo = Vec::new();
    let walls: Vec<usize> = (0..cells.len()).filter(|&i| cells[i]).collect();
    for first in walls {
        if seen[first] {
            continue;
        }
        seen[first] = true;
        group.clear();
        todo.push(first);
        while let Some(i) = todo.pop() {
            group.push(i);
            let (x, y) = (i % w, i / w);
            for ny in y.saturating_sub(1)..(y + 2).min(h) {
                for nx in x.saturating_sub(1)..(x + 2).min(w) {
                    let j = ny * w + nx;
                    if cells[j] && !seen[j] {
                        seen[j] = true;
                        todo.push(j);
                    }
                }
            }
        }
        if group.len() < least {
            for &i in &group {
                cells[i] = false;
            }
        }
    }
}

/// A map of the cells, centred on 0, as a scene's floor is. The first row
/// of the cells is the top of the map. Fails when they reach farther than
/// maps do.
pub(crate) fn to_map(cells: &[bool], w: usize, h: usize) -> anyhow::Result<GridMap> {
    let corner = [-(w as f64) * CELL / 2.0, -(h as f64) * CELL / 2.0];
    let wall = |col: usize, row: usize| Some(cells[(h - 1 - row) * w + col]);
    GridMap::drawn(corner, [w, h], CELL, wall)
}

/// A cell near the middle with no walls around it, as x and y in metres
/// from the middle; the middle when there is none.
fn free_middle(cells: &[bool], w: usize, h: usize) -> [f32; 2] {
    let free = |x: usize, y: usize| {
        let mut ys = y.saturating_sub(ROOM)..(y + ROOM + 1).min(h);
        let xs = x.saturating_sub(ROOM)..(x + ROOM + 1).min(w);
        ys.all(|y| xs.clone().all(|x| !cells[y * w + x]))
    };
    let (cx, cy) = ((w / 2) as isize, (h / 2) as isize);
    for d in 0..=(w.max(h) / 2) as isize {
        for i in -d..=d {
            let near = [
                (cx + i, cy - d),
                (cx + i, cy + d),
                (cx - d, cy + i),
                (cx + d, cy + i),
            ];
            for (x, y) in near {
                let inside = (0..w as isize).contains(&x) && (0..h as isize).contains(&y);
                if inside && free(x as usize, y as usize) {
                    return in_metres([x as f64 + 0.5, y as f64 + 0.5], w, h);
                }
            }
        }
    }
    [0.0; 2]
}

/// A place counted in cells from the top left corner of `w` by `h` cells,
/// as x and y in metres from their middle.
fn in_metres([x, y]: [f64; 2], w: usize, h: usize) -> [f32; 2] {
    let x = x * CELL - w as f64 * CELL / 2.0;
    let y = h as f64 * CELL / 2.0 - y * CELL;
    [x as f32, y as f32]
}

/// The settings that walls were found with: metres per pixel (as bits),
/// darkness in percent, whether small marks are left out, and how small.
type Key = (u64, u8, bool, usize);

/// The walls found with some settings, kept until a setting changes.
struct Walls {
    key: Key,
    w: usize,
    h: usize,
    cells: Vec<bool>,
    /// The map of the walls, or why there is none.
    map: Result<GridMap, String>,
    /// Where the robot starts unless another place is clicked, in metres.
    middle: [f32; 2],
    /// The walls in red, to show over the picture.
    overlay: Option<egui::TextureHandle>,
}

/// Finds the walls of `plan` with the settings of `key`.
fn find_walls(ctx: &egui::Context, plan: &Plan, key: Key) -> Walls {
    let (bits, darkness, specks, least) = key;
    let mpp = f64::from_bits(bits);
    let [wide, high] = [plan.width, plan.height].map(|n| n as f64 * mpp);
    if wide.max(high) > TOO_LARGE {
        let text = format!(
            "the plan would be {wide:.0} m x {high:.0} m, but maps here reach only 200 m x 200 m"
        );
        return Walls {
            key,
            w: 0,
            h: 0,
            cells: Vec::new(),
            map: Err(text),
            middle: [0.0; 2],
            overlay: None,
        };
    }
    let dark = (u32::from(darkness) * 255 / 100) as u8;
    let (w, h, mut cells) = wall_cells(plan, mpp, dark, SHARE);
    if specks {
        drop_specks(&mut cells, w, h, least);
    }
    let map = to_map(&cells, w, h).map_err(|e| format!("{e:#}"));
    let middle = free_middle(&cells, w, h);
    let tint = |wall: &bool| if *wall { TINT } else { CLEAR };
    let image = egui::ColorImage::new([w, h], cells.iter().map(tint).collect());
    let options = egui::TextureOptions::NEAREST;
    let overlay = ctx.load_texture("floor plan walls", image, options);
    Walls {
        key,
        w,
        h,
        cells,
        map,
        middle,
        overlay: Some(overlay),
    }
}

/// The floor plan in the import wizard: its picture and what was chosen.
pub(crate) struct FloorPlan {
    /// The picture's file, and the picture read from it or why it cannot be.
    file: PathBuf,
    plan: Option<Result<Arc<Plan>, String>>,
    /// For a PDF: the page read, from 1, the page chosen, and how many
    /// pages it has, once that is known.
    page: usize,
    want: usize,
    pages: Option<usize>,
    /// The PDF's page, being read in the background.
    reading: Option<JoinHandle<PdfPage>>,
    /// The picture as it shows, made once.
    picture: Option<egui::TextureHandle>,
    /// The step shown, from 0.
    step: usize,
    /// How large the picture shows, in percent.
    zoom: f32,
    /// The ends of the length that is known, in the picture's pixels.
    clicks: Vec<[f32; 2]>,
    /// How long that is, in metres.
    metres: f64,
    /// How dark a pixel must be to be part of a wall, in percent.
    darkness: u8,
    /// Whether small marks are left out, and below how many cells.
    specks: bool,
    least: usize,
    /// Where the robot starts, in the picture's pixels, if it was clicked.
    start: Option<[f32; 2]>,
    name: String,
    walls: Option<Walls>,
}

impl Default for FloorPlan {
    fn default() -> Self {
        Self {
            file: PathBuf::new(),
            plan: None,
            page: 1,
            want: 1,
            pages: None,
            reading: None,
            picture: None,
            step: 0,
            zoom: 100.0,
            clicks: Vec::new(),
            metres: 5.0,
            darkness: 50,
            specks: true,
            least: 8,
            start: None,
            name: String::new(),
            walls: None,
        }
    }
}

impl FloorPlan {
    /// Starts again with the picture in `file`. A PDF is read later, in
    /// the background.
    fn open(&mut self, file: &Path) {
        let stem = file.file_stem().unwrap_or_default().to_string_lossy();
        let plan = if is_pdf(file) {
            None
        } else {
            Some(read(file).map(Arc::new).map_err(|e| format!("{e:#}")))
        };
        *self = Self {
            file: file.to_owned(),
            plan,
            name: format!("Plan {stem}"),
            ..Self::default()
        };
    }

    /// Starts again with another page of the PDF, keeping the name.
    fn turn_to(&mut self, page: usize) {
        let file = std::mem::take(&mut self.file);
        let name = std::mem::take(&mut self.name);
        *self = Self {
            file,
            name,
            page,
            want: page,
            pages: self.pages,
            ..Self::default()
        };
    }

    /// Metres per pixel, once both ends of the known length are clicked.
    fn scale(&self) -> Option<f64> {
        match self.clicks[..] {
            [a, b] => metres_per_pixel(a, b, self.metres),
            _ => None,
        }
    }
}

/// The third page of the import wizard for a floor plan in `file`. Returns
/// what making the scene gave, once it was made.
pub(crate) fn check(
    ui: &mut egui::Ui,
    fp: &mut FloorPlan,
    file: &Path,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
    files: &mut Files,
) -> Option<anyhow::Result<()>> {
    if fp.file != file {
        fp.open(file);
    }
    let pdf = is_pdf(file);
    if pdf {
        if fp.plan.is_none() {
            read_page(ui, fp, files.0.folder());
        }
        page_choice(ui, fp);
    }
    let plan = match &fp.plan {
        Some(Ok(plan)) => plan.clone(),
        Some(Err(e)) => {
            ui.colored_label(red(), format!("This file cannot be used: {e}"));
            if pdf && ui.button("Try again").clicked() {
                fp.plan = None;
            }
            return None;
        }
        None => return None,
    };
    let mpp = fp.scale();
    let ready = fp.walls.as_ref().is_some_and(|w| w.map.is_ok());
    let can = [true, mpp.is_some(), mpp.is_some() && ready];
    ui.horizontal(|ui| {
        for (i, name) in STEPS.iter().enumerate() {
            let text = format!("{}. {name}", i + 1);
            if ui.selectable_label(fp.step == i, text).clicked() && can[i] {
                fp.step = i;
            }
        }
    });
    if mpp.is_none() {
        fp.step = 0;
    }
    let mut dragging = false;
    if fp.step == 0 {
        scale(ui, fp, &plan, mpp);
    } else if fp.step == 1 {
        dragging = settings(ui, fp);
    }
    // The walls are found again only when a setting changes, and not while
    // a setting is dragged.
    if fp.step > 0
        && !dragging
        && let Some(mpp) = mpp
    {
        let key = (mpp.to_bits(), fp.darkness, fp.specks, fp.least);
        if fp.walls.as_ref().is_none_or(|w| w.key != key) {
            fp.walls = Some(find_walls(ui.ctx(), &plan, key));
        }
    }
    let mut made = None;
    match fp.step {
        0 => {}
        1 => walls_found(ui, fp),
        _ => made = start(ui, fp, session, options, files),
    }
    if let Some(clicked) = show(ui, fp, &plan) {
        match fp.step {
            0 if fp.clicks.len() < 2 => fp.clicks.push(clicked),
            0 => fp.clicks = vec![clicked],
            1 => {}
            _ => fp.start = Some(clicked),
        }
    }
    made
}

/// Reads the PDF's page in the background, once Robo-Sim's Python has what
/// it needs, and says so meanwhile.
fn read_page(ui: &mut egui::Ui, fp: &mut FloorPlan, data: &Path) {
    if let Some(reading) = fp.reading.take_if(|r| r.is_finished()) {
        let read = match reading.join() {
            Ok(read) => read,
            Err(_) => Err("reading the PDF stopped".into()),
        };
        match read {
            Ok((plan, pages)) => {
                fp.pages = Some(pages);
                fp.plan = Some(Ok(Arc::new(plan)));
            }
            Err(e) => fp.plan = Some(Err(e)),
        }
        return;
    }
    if fp.reading.is_some() {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.label(READING);
        });
        ui.ctx().request_repaint_after(Duration::from_millis(100));
        return;
    }
    if !can_read_pdf(ui, data) {
        return;
    }
    let (file, page, data) = (fp.file.clone(), fp.page, data.to_owned());
    fp.reading = Some(std::thread::spawn(move || read_pdf(&file, page, &data)));
    ui.ctx().request_repaint();
}

/// Whether Robo-Sim's Python can read PDFs. If it cannot, says so, with a
/// button that installs what it needs.
fn can_read_pdf(ui: &mut egui::Ui, data: &Path) -> bool {
    let Some(missing) = helper::missing(&[PDF_PACKAGE], data) else {
        helper::checking(ui);
        return false;
    };
    if missing.is_empty() {
        return true;
    }
    ui.colored_label(orange(), NEEDS_PDF);
    let busy = helper::busy();
    let button = egui::Button::new("Install pypdfium2");
    let button = ui.add_enabled(!busy, button);
    if button.on_disabled_hover_text(INSTALLING).clicked() {
        helper::install(&[PDF_PACKAGE], data);
    }
    if let Some(said) = helper::installing() {
        ui.weak(said);
    }
    // Once it is installed, Python is asked again.
    if busy {
        ui.ctx().request_repaint_after(Duration::from_millis(300));
    }
    false
}

/// Which page of a PDF of several pages is read.
fn page_choice(ui: &mut egui::Ui, fp: &mut FloorPlan) {
    let Some(pages) = fp.pages.filter(|n| *n > 1) else {
        return;
    };
    ui.horizontal(|ui| {
        ui.label("Page");
        ui.add(egui::DragValue::new(&mut fp.want).range(1..=pages));
        ui.label(format!("of {pages}"));
        let other = fp.want != fp.page && fp.reading.is_none();
        if other && ui.button("Show this page").clicked() {
            let want = fp.want;
            fp.turn_to(want);
        }
    });
}

/// Step 1: two clicks and a length give the scale.
fn scale(ui: &mut egui::Ui, fp: &mut FloorPlan, plan: &Plan, mpp: Option<f64>) {
    let text =
        "Click both ends of something whose length you know, such as a wall or the scale bar.";
    ui.label(text);
    let length = egui::DragValue::new(&mut fp.metres)
        .range(0.01..=1000.0)
        .speed(0.01)
        .fixed_decimals(2);
    ui.horizontal(|ui| {
        ui.label("That is");
        ui.add(length);
        ui.label("m long");
    });
    match mpp {
        Some(mpp) => {
            let cm = mpp * 100.0;
            let [wide, high] = [plan.width, plan.height].map(|n| n as f64 * mpp);
            ui.label(format!(
                "1 pixel = {cm:.1} cm. The plan is {wide:.0} × {high:.0} m."
            ));
            if ui.button("Next: Walls").clicked() {
                fp.step = 1;
            }
        }
        None => {
            let text = format!("{} of 2 ends clicked.", fp.clicks.len());
            ui.weak(text);
        }
    }
    if plan.shrunk {
        ui.weak("The picture is very large, so it was made smaller. The scale still works.");
    }
}

/// Step 2: which dark lines are walls. Returns whether a setting is being
/// dragged.
fn settings(ui: &mut egui::Ui, fp: &mut FloorPlan) -> bool {
    let darkness = egui::Slider::new(&mut fp.darkness, 5..=95);
    let darkness = darkness.suffix(" %").text("How dark is a wall");
    let mut dragging = ui.add(darkness).dragged();
    ui.checkbox(&mut fp.specks, "Leave out small marks (text, symbols)");
    if fp.specks {
        ui.indent("specks", |ui| {
            ui.horizontal(|ui| {
                ui.label("Smaller than");
                let least = egui::DragValue::new(&mut fp.least).range(2..=500);
                dragging |= ui.add(least).dragged();
                ui.label("cells of 10 cm");
            });
        });
    }
    dragging
}

/// The end of step 2: whether a scene can be made of the walls found.
fn walls_found(ui: &mut egui::Ui, fp: &mut FloorPlan) {
    ui.weak("The walls found show in red.");
    match fp.walls.as_ref().map(|w| &w.map) {
        Some(Ok(_)) => {
            if ui.button("Next: Start and name").clicked() {
                fp.step = 2;
            }
        }
        Some(Err(e)) => {
            ui.colored_label(red(), format!("No scene can be made: {e}"));
        }
        None => {}
    }
}

/// Step 3: where the robot starts, the scene's name, and making it.
fn start(
    ui: &mut egui::Ui,
    fp: &mut FloorPlan,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
    files: &mut Files,
) -> Option<anyhow::Result<()>> {
    let (Some(mpp), Some(walls)) = (fp.scale(), &fp.walls) else {
        return None;
    };
    let text =
        "Click where the robot starts. Without a click, it starts in a free place near the middle.";
    ui.label(text);
    // The click, in cells from the top left corner.
    let clicked = fp.start.map(|p| p.map(|n| f64::from(n) * mpp / CELL));
    let on_wall = clicked.is_some_and(|[x, y]| {
        let (col, row) = (x as usize, y as usize);
        col < walls.w && row < walls.h && walls.cells[row * walls.w + col]
    });
    if on_wall {
        ui.colored_label(orange(), "That is on a wall: click a free place.");
    } else if clicked.is_some() {
        ui.colored_label(green(), "The robot starts where the green dot is.");
    }
    ui.horizontal(|ui| {
        ui.label("Name");
        let field = ui.text_edit_singleline(&mut fp.name);
        crate::text_menu::menu(&field, true);
    });
    let name = fp.name.trim();
    let map = match &walls.map {
        Ok(map) => Some(map),
        Err(e) => {
            ui.colored_label(red(), format!("No scene can be made: {e}"));
            None
        }
    };
    let button = egui::Button::new("Make the scene");
    let can = map.is_some() && !name.is_empty();
    let button = ui.add_enabled(can, button);
    if button.on_disabled_hover_text(MAKE_FIRST).clicked()
        && let Some(map) = map
    {
        let at = clicked.map(|p| in_metres(p, walls.w, walls.h));
        let [x, y] = at.unwrap_or(walls.middle);
        let made = crate::panel::scene_from_map(map, name, [x, y, 0.0], session, options, files);
        return Some(made);
    }
    None
}

/// Shows the picture, with the walls found over it after the first step,
/// and the points clicked. Returns where it was clicked, in its pixels.
fn show(ui: &mut egui::Ui, fp: &mut FloorPlan, plan: &Plan) -> Option<[f32; 2]> {
    let zoom = egui::Slider::new(&mut fp.zoom, 25.0..=400.0);
    ui.add(zoom.suffix(" %").text("Zoom"));
    let ctx = ui.ctx().clone();
    let picture = fp.picture.get_or_insert_with(|| texture_of(&ctx, plan));
    let picture = picture.id();
    let [w, h] = [plan.width, plan.height].map(|n| n as f32);
    let fit = (AREA[0] / w).min(AREA[1] / h);
    let size = egui::vec2(w, h) * fit * fp.zoom / 100.0;
    let shown = egui::ScrollArea::both()
        .id_salt("floor plan")
        .max_height(AREA[1])
        .show(ui, |ui| {
            let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
            let painter = ui.painter_at(rect);
            let uv = egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
            painter.image(picture, rect, uv, egui::Color32::WHITE);
            // Screen points per pixel of the picture.
            let scale = rect.width() / w;
            let at = |p: [f32; 2]| rect.min + egui::vec2(p[0], p[1]) * scale;
            if fp.step > 0
                && let Some(walls) = &fp.walls
                && let Some(overlay) = &walls.overlay
            {
                let mpp = f64::from_bits(walls.key.0);
                let cells = [walls.w, walls.h].map(|n| (n as f64 * CELL / mpp) as f32);
                let cover = egui::vec2(cells[0], cells[1]) * scale;
                let over = egui::Rect::from_min_size(rect.min, cover);
                painter.image(overlay.id(), over, uv, egui::Color32::WHITE);
            }
            if fp.step == 0 {
                let ends: Vec<egui::Pos2> = fp.clicks.iter().map(|p| at(*p)).collect();
                if let [a, b] = ends[..] {
                    painter.line_segment([a, b], (2.0, orange()));
                }
                for end in ends {
                    painter.circle_filled(end, 4.0, orange());
                }
            }
            if fp.step == 2
                && let Some(start) = fp.start
            {
                painter.circle_filled(at(start), 6.0, green());
            }
            if !response.clicked() {
                return None;
            }
            let p = (response.interact_pointer_pos()? - rect.min) / scale;
            Some([p.x, p.y])
        });
    shown.inner
}

/// The picture of `plan` as a texture, at most `SHOWN` pixels on a side.
fn texture_of(ctx: &egui::Context, plan: &Plan) -> egui::TextureHandle {
    let size = [plan.width, plan.height];
    let (size, grey) = shrink(plan.grey.clone(), size, SHOWN);
    let image = egui::ColorImage::from_gray(size, &grey);
    ctx.load_texture("floor plan", image, egui::TextureOptions::LINEAR)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A white plan with a dark frame, `thick` pixels wide, `inset` pixels
    /// from its edges.
    fn framed(width: usize, height: usize, inset: usize, thick: usize) -> Plan {
        let mut grey = vec![255; width * height];
        let edge = |n: usize, side: usize| n < inset + thick || n >= side - inset - thick;
        for y in inset..height - inset {
            for x in inset..width - inset {
                if edge(x, width) || edge(y, height) {
                    grey[y * width + x] = 0;
                }
            }
        }
        Plan {
            width,
            height,
            grey,
            shrunk: false,
        }
    }

    #[test]
    fn scale_from_two_clicks() {
        let mpp = metres_per_pixel([0.0, 0.0], [100.0, 0.0], 5.0).unwrap();
        assert!((mpp - 0.05).abs() < 1e-9);
        assert_eq!(metres_per_pixel([3.0, 4.0], [3.0, 4.0], 5.0), None);
    }

    #[test]
    fn a_frame_becomes_closed_walls() {
        let plan = framed(200, 100, 20, 2);
        let (w, h, cells) = wall_cells(&plan, 0.05, 128, SHARE);
        assert_eq!((w, h), (100, 50));
        // The frame is cells 10 to 89 across and 10 to 39 down.
        for i in 10..90 {
            assert!(cells[10 * w + i] && cells[39 * w + i], "column {i}");
        }
        for i in 10..40 {
            assert!(cells[i * w + 10] && cells[i * w + 89], "row {i}");
        }
        assert!(!cells[25 * w + 50]);
        assert!(!cells[5 * w + 5]);
        let map = to_map(&cells, w, h).unwrap();
        let scene = robo_sim::Scene::from_map(&map, "Plan", [0.0; 3]);
        assert!(scene.boxes.len() >= 4, "{} boxes", scene.boxes.len());
        assert!(scene.cylinders.is_empty());
    }

    #[test]
    fn specks_go_and_walls_stay() {
        let (w, h) = (20, 10);
        let mut cells = vec![false; w * h];
        // A wall along row 2, and a speck of 3 cells.
        for x in 0..w {
            cells[2 * w + x] = true;
        }
        for x in 5..8 {
            cells[7 * w + x] = true;
        }
        drop_specks(&mut cells, w, h, 5);
        assert!((0..w).all(|x| cells[2 * w + x]));
        assert!(!cells[7 * w + 6]);
        assert_eq!(cells.iter().filter(|c| **c).count(), w);
    }

    #[test]
    fn a_plan_too_large_for_a_map() {
        // 210 m on a side, at 10 cm a cell: more than maps reach.
        let n = 2100;
        let cells = vec![false; n * n];
        let e = to_map(&cells, n, n).err().unwrap();
        assert!(format!("{e:#}").contains("reach only"), "{e:#}");
    }

    #[test]
    fn garbage_is_no_picture() {
        let file = std::env::temp_dir().join(format!("robo-plan-bad-{}.png", std::process::id()));
        std::fs::write(&file, b"not a picture").unwrap();
        let e = read(&file).err().unwrap();
        std::fs::remove_file(&file).ok();
        assert!(format!("{e:#}").contains("cannot be read"), "{e:#}");
    }

    #[test]
    fn pdfs_by_their_names() {
        assert!(is_pdf(Path::new("plans/floor 2.PDF")));
        assert!(is_pdf(Path::new("plan.pdf")));
        assert!(!is_pdf(Path::new("plan.png")));
        assert!(!is_pdf(Path::new("pdf")));
    }

    #[test]
    fn the_pdf_helper_is_told_the_page_and_where_to_put_it() {
        let (file, out) = (Path::new("-odd name.pdf"), Path::new("out.png"));
        let args = pdf_args(file, 3, out);
        let want = ["--page", "3", "--out", "out.png", "--", "-odd name.pdf"];
        assert_eq!(args, want);
    }

    #[test]
    fn each_page_picture_has_its_own_file() {
        let (a, b) = (page_picture(), page_picture());
        assert_ne!(a, b);
        assert!(a.extension().is_some_and(|e| e == "png"));
        assert!(a.starts_with(std::env::temp_dir()));
    }

    #[test]
    fn a_pdf_waits_to_be_read() {
        let mut fp = FloorPlan::default();
        fp.open(Path::new("no such plan.pdf"));
        assert!(fp.plan.is_none() && fp.reading.is_none());
        assert_eq!(fp.name, "Plan no such plan");
        fp.pages = Some(4);
        fp.turn_to(3);
        assert_eq!((fp.page, fp.want, fp.pages), (3, 3, Some(4)));
        assert_eq!(fp.name, "Plan no such plan");
    }

    #[test]
    fn a_png_reads_back() {
        let file = std::env::temp_dir().join(format!("robo-plan-{}.png", std::process::id()));
        let plan = framed(40, 30, 5, 2);
        let colours = image::ExtendedColorType::L8;
        image::save_buffer(&file, &plan.grey, 40, 30, colours).unwrap();
        let back = read(&file);
        std::fs::remove_file(&file).ok();
        let back = back.unwrap();
        assert_eq!((back.width, back.height), (40, 30));
        assert_eq!(back.grey, plan.grey);
        assert!(!back.shrunk);
    }
}
