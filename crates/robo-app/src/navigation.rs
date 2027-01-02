//! The Navigation window, which docks. Four tabs at its top: Route, the
//! stops that the robot goes to and what it does at each (see
//! [`crate::route`]); Map, the map that it draws, and the steps to map a real
//! place (see [`crate::mapping`]); Runs, what the robots did, recorded to
//! play back with a ghost (see [`crate::runs`]); and Settings, how it maps,
//! finds where it is and plans its way.

use crate::editor::Editor;
use crate::files::write_atomic;
use crate::importer::Importer;
use crate::mapping::{Guide, Reach};
use crate::panel::{Files, make_scene};
use crate::programs::{Chats, Programs};
use crate::properties::restart_keeping_notice;
use crate::real::RealWindow;
use crate::session::Session;
use crate::theme::orange;
use crate::{Options, Show, restart};
use bevy::prelude::*;
use bevy_egui::egui;
use egui::{Color32, RichText, Stroke};
use robo_brain::{CELL, Workings};
use robo_msgs::{ArmPlanner, DriveMethod, Localization, MapMethod, Planner, RobotConfig};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

const NO_LASER: &str = "This robot draws no map: it needs a laser scanner, a 3D lidar, or a \
                        depth camera used as a scanner.";
const NO_MAP: &str = "No map yet. It grows from what the laser scanner sees as the robot drives.";
const NO_ARM: &str = "An arm does not drive around, so it draws no map. Choose a robot on wheels \
                      or legs to map a place.";
const SAVE_MAP: &str = "In the format of ROS, so that the real robot can start from it and find \
                        where it stands";
const LOAD_MAP: &str = "A map that a ROS robot drew, such as one from slam_toolbox: choose its \
                        .yaml file. It becomes a scene with walls where the map is occupied. Its \
                        .yaml file can also be dropped on the window.";
const MAKE_SCENE: &str = "A new scene whose walls are this map, to practise in the real place. \
                          The simulation then starts in it.";
const CLEAR: &str = "Forget the walls drawn so far. The robot stays where it is, and what its \
                     laser sees now is drawn again at once.";
const REAL_PLACE: &str = "Step by step: map a real place with the robot, or with a lidar in your \
                          hand, and make a scene of it to practise in";
const METHODS: &str = "How the robot maps, finds where it is and plans its way. A change is \
                       saved in the robot's file, and the simulation starts again.";
const METHODS_REAL: &str = "These come from the robot's file. A known map and a perfect place \
                            work only in the simulation.";
const WORKINGS: &str = "Draws on the map what the methods try: the particle filter's guesses, \
                        the cells a search looked at, the RRT* tree, and the ways DWA imagined. \
                        It costs a little time.";
const START_AGAIN: &str = "The simulation starts again from the beginning, with an empty map. \
                           Key: R";

/// The colours of the map's picture.
const WALL: Color32 = Color32::from_rgb(191, 115, 255);
const PATH: Color32 = Color32::from_rgb(51, 242, 128);
const SPOT: Color32 = Color32::from_rgb(90, 166, 255);
const ROBOT: Color32 = Color32::from_rgb(255, 150, 40);
const TRIED: Color32 = Color32::from_rgba_premultiplied(120, 120, 120, 120);
/// The most cells, branches or guesses drawn of each kind, to stay quick.
const MOST_DRAWN: usize = 2000;

/// The height of the map's picture, in points.
const PICTURE_HEIGHT: f32 = 260.0;
/// How often a growing map is drawn again, at most.
const REDRAW: Duration = Duration::from_millis(500);
/// How often to look whether the map is saved.
const LOOK_AGAIN: Duration = Duration::from_secs(2);

/// The tabs at the top of the window.
#[derive(Clone, Copy, Default, PartialEq)]
enum Page {
    #[default]
    Route,
    Map,
    Runs,
    Settings,
}

impl Page {
    const ALL: [Page; 4] = [Page::Route, Page::Map, Page::Runs, Page::Settings];

    fn title(self) -> &'static str {
        match self {
            Page::Route => "Route",
            Page::Map => "Map",
            Page::Runs => "Runs",
            Page::Settings => "Settings",
        }
    }

    fn about(self) -> &'static str {
        match self {
            Page::Route => "The spots and places to go to, in order, and what to do at each",
            Page::Map => "The map that the robot draws, and how to map a real place",
            Page::Runs => "What the robots did, recorded to play back with a ghost",
            Page::Settings => "How the robot maps, finds where it is and plans its way",
        }
    }
}

/// What the window remembers between frames.
#[derive(Resource, Default)]
pub struct Navigation {
    /// The tab that shows.
    page: Page,
    picture: Option<Picture>,
    saved: Option<Saved>,
    /// The steps to map a real place.
    guide: Guide,
    /// Unfold the steps to map a real place, once.
    unfold: bool,
    /// Show what the methods of navigation try.
    workings: bool,
    /// The simulation that was last told about `workings`.
    told: Option<(u32, bool)>,
}

/// The inside of the Navigation window: its tabs, and the one chosen.
#[allow(clippy::too_many_arguments)] // a system, which gets what it needs
pub fn tab(
    InMut(ui): InMut<egui::Ui>,
    mut nav: ResMut<Navigation>,
    mut route: ResMut<crate::route::Route>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut show: ResMut<Show>,
    mut files: ResMut<Files>,
    mut importer: ResMut<Importer>,
    mut real: ResMut<RealWindow>,
    mut editor: ResMut<Editor>,
    mut runs: ResMut<crate::runs::Runs>,
    (programs, chats): (Res<Programs>, Res<Chats>),
) {
    let nav = &mut *nav;
    let session = &mut *session;
    if std::mem::take(&mut show.open_map) {
        nav.page = Page::Map;
    }
    // Runs and ghost, from a menu.
    if std::mem::take(&mut show.runs) {
        nav.page = Page::Runs;
    }
    // Map a real place, from a menu: the Map tab, at its steps.
    if std::mem::take(&mut show.mapping) {
        nav.page = Page::Map;
        nav.unfold = true;
        nav.guide.jump();
    }
    ui.horizontal(|ui| {
        for page in Page::ALL {
            let text = RichText::new(page.title()).strong();
            let tab = ui.selectable_value(&mut nav.page, page, text);
            tab.on_hover_text(page.about());
        }
    });
    ui.separator();
    // With several robots: which one the window acts on.
    if session.names.len() >= 2 {
        let name = session.chosen_name();
        ui.weak(format!(
            "Acting on: {name} — choose another at the top of the panel"
        ));
    }
    match nav.page {
        Page::Route => crate::route::ui(ui, &mut route, session, &files, &mut runs),
        Page::Map => {
            let mut reach = Reach {
                session: &mut *session,
                options: options.reborrow(),
                files: &mut files,
                show: &mut show,
                real: &mut real,
                editor: &mut editor,
            };
            map_tab(ui, nav, &mut reach, &mut importer);
        }
        Page::Runs => {
            crate::runs::page(ui, &mut runs, session, &options, &files, &programs, &chats);
        }
        Page::Settings => methods(ui, nav, session, &options),
    }
    tell_workings(nav, session, show.navigation);
}

impl Navigation {
    /// Whether the window's Runs tab shows, or its Route tab: the ghost of a
    /// run shows in the 3D view while the window is open at one of them.
    pub fn shows(&self) -> (bool, bool) {
        (self.page == Page::Runs, self.page == Page::Route)
    }
}

/// Stops keeping what the methods of navigation try once the window is
/// closed, as it costs time in every step. The window turns it on again.
pub fn drop_workings(mut nav: ResMut<Navigation>, show: Res<Show>, mut session: ResMut<Session>) {
    let off = Some((session.generation, false));
    if !show.navigation && nav.told.is_some() && nav.told != off {
        tell_workings(&mut nav, &mut session, false);
    }
}

/// The Map tab: the map's tools and picture, then the steps to map a real
/// place, folded away until they are wanted.
fn map_tab(
    ui: &mut egui::Ui,
    nav: &mut Navigation,
    reach: &mut Reach<'_>,
    importer: &mut Importer,
) {
    let unfold = std::mem::take(&mut nav.unfold);
    if reach.session.is_arm() {
        ui.weak(NO_ARM);
        return;
    }
    let file = reach.options.map_file_for(reach.session);
    let there = is_saved(&mut nav.saved, &file);
    map(
        ui,
        nav,
        reach.session,
        &mut reach.options,
        reach.files,
        importer,
        there,
    );
    ui.add_space(6.0);
    let header = RichText::new("Map a real place").strong();
    let response = egui::CollapsingHeader::new(header)
        .default_open(false)
        .open(unfold.then_some(true))
        .show(ui, |ui| {
            crate::mapping::steps(ui, &mut nav.guide, reach, there);
        });
    response.header_response.on_hover_text(REAL_PLACE);
}

/// How the robot maps, finds where it is and plans: a choice of each, which
/// is saved in the robot's file.
fn methods(ui: &mut egui::Ui, nav: &mut Navigation, session: &mut Session, options: &Options) {
    let now = session.cfg.navigation;
    let real = session.is_real();
    let arm = session.is_arm();
    ui.weak(if real { METHODS_REAL } else { METHODS });
    let mut chosen = None;
    let free = !real && options.replay.is_none();
    ui.add_enabled_ui(free, |ui| {
        egui::Grid::new("methods").num_columns(2).show(ui, |ui| {
            if arm {
                let new = pick(ui, "Arm planning", now.arm_planner, &ArmPlanner::ALL);
                chosen = new.map(|m| ("arm_planner", m.name()));
                return;
            }
            let new = pick(ui, "Map", now.mapping, &MapMethod::ALL);
            chosen = chosen.or(new.map(|m| ("mapping", m.name())));
            let new = pick(ui, "Finding itself", now.localization, &Localization::ALL);
            chosen = chosen.or(new.map(|m| ("localization", m.name())));
            let new = pick(ui, "Planning", now.planner, &Planner::ALL);
            chosen = chosen.or(new.map(|m| ("planner", m.name())));
            let new = pick(ui, "Driving", now.driving, &DriveMethod::ALL);
            chosen = chosen.or(new.map(|m| ("driving", m.name())));
        });
    });
    if !arm {
        ui.weak(now.mapping.about());
        ui.weak(now.localization.about());
        ui.weak(now.planner.about());
        ui.weak(now.driving.about());
        if !real {
            let show = ui.checkbox(&mut nav.workings, "Show how it works");
            show.on_hover_text(WORKINGS);
        }
    } else {
        ui.weak(now.arm_planner.about());
    }
    if let Some((key, value)) = chosen {
        match set_method(session, options, key, value) {
            Ok(()) => restart_keeping_notice(session, options),
            Err(e) => session.error = Some(format!("{e:#}")),
        }
    }
}

/// A way of doing one part of navigation, as the robot file spells it.
trait Method: Copy + PartialEq {
    fn name(self) -> &'static str;
    fn about(self) -> &'static str;
}

macro_rules! methods {
    ($($kind:ty),*) => {
        $(impl Method for $kind {
            fn name(self) -> &'static str {
                <$kind>::name(self)
            }
            fn about(self) -> &'static str {
                <$kind>::about(self)
            }
        })*
    };
}

methods!(MapMethod, Localization, Planner, DriveMethod, ArmPlanner);

/// One choice of method, in a grid's row. Some when another was chosen.
fn pick<T: Method>(ui: &mut egui::Ui, label: &str, now: T, all: &[T]) -> Option<T> {
    ui.label(label);
    let mut chosen = now;
    egui::ComboBox::from_id_salt(label)
        .selected_text(now.name())
        .show_ui(ui, |ui| {
            for &one in all {
                ui.selectable_value(&mut chosen, one, one.name())
                    .on_hover_text(one.about());
            }
        });
    ui.end_row();
    (chosen != now).then_some(chosen)
}

/// Puts `key = "value"` in the chosen robot file's `[navigation]`. Another
/// robot whose file is shared gets a copy of its own first.
fn set_method(
    session: &mut Session,
    options: &Options,
    key: &str,
    value: &str,
) -> anyhow::Result<()> {
    let robot = crate::crew::own_file(session, options)?;
    let text = std::fs::read_to_string(&robot)?;
    let value = format!("{value:?}");
    let text = RobotConfig::change(&text, "navigation", key, &value)?;
    write_atomic(&robot, text)?;
    Ok(())
}

/// Tells a new simulation's brain, or the same one after a change, whether
/// to keep what its methods try: only then does it cost time. Only while
/// the window is `open`.
fn tell_workings(nav: &mut Navigation, session: &mut Session, open: bool) {
    let wanted = (
        session.generation,
        open && nav.workings && !session.is_arm(),
    );
    if nav.told == Some(wanted) {
        return;
    }
    if let Some((run, _)) = session.for_program() {
        for i in 0..run.sim.robots() {
            run.pilot_mut(i).brain.show_workings(wanted.1);
        }
    }
    nav.told = Some(wanted);
}

/// Whether the map for the scene is saved, as last looked up.
struct Saved {
    file: PathBuf,
    there: bool,
    at: Instant,
}

/// Whether `file` is there. The disk is asked every few seconds at most.
fn is_saved(saved: &mut Option<Saved>, file: &Path) -> bool {
    let fresh = saved.as_ref();
    let fresh = fresh.filter(|s| s.file == file && s.at.elapsed() < LOOK_AGAIN);
    if let Some(known) = fresh {
        return known.there;
    }
    let there = file.exists();
    *saved = Some(Saved {
        file: file.to_path_buf(),
        there,
        at: Instant::now(),
    });
    there
}

/// Saves, loads and clears the map, makes a scene of it, and shows it from
/// above. `there`: the map of this scene is saved.
fn map(
    ui: &mut egui::Ui,
    nav: &mut Navigation,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
    files: &mut Files,
    importer: &mut Importer,
    there: bool,
) {
    if session.cfg.lidar().is_none() {
        ui.weak(NO_LASER);
        return;
    }
    if let Some(real) = session.real_robot() {
        let topic = &session.cfg.topics.map;
        match real.robot_map {
            Some(true) => {
                ui.label(format!(
                    "This is the robot's own map, from '{topic}'. It changes when the robot's \
                     map does."
                ));
            }
            Some(false) => {
                let text = "The robot's map has arrived. It is shown once the robot says where \
                            it is on it.";
                ui.colored_label(orange(), text);
            }
            None if !topic.is_empty() => {
                ui.weak(format!("Waiting for the robot's own map, on '{topic}'."));
            }
            None => {}
        }
    }
    let file = options.map_file_for(session);
    let drawn = !session.view.map.is_empty();
    ui.horizontal_wrapped(|ui| {
        let save = ui.add_enabled(drawn, egui::Button::new("Save map"));
        if save
            .on_hover_text(SAVE_MAP)
            .on_disabled_hover_text(NO_MAP)
            .clicked()
        {
            session.save_map(file.clone());
            nav.saved = None;
        }
        let load = ui.button("Load a ROS map…");
        if load.on_hover_text(LOAD_MAP).clicked() {
            importer.find_map();
        }
    });
    let make = egui::Button::new("Make a practice scene from this map");
    let make = ui.add_enabled(drawn || there, make);
    if make
        .on_hover_text(MAKE_SCENE)
        .on_disabled_hover_text(NO_MAP)
        .clicked()
    {
        make_scene(session, options, files);
    }
    if !session.is_real() {
        ui.horizontal_wrapped(|ui| {
            let clear = ui.add_enabled(drawn, egui::Button::new("Clear the map"));
            let clear = clear.on_disabled_hover_text(NO_MAP);
            if clear.on_hover_text(CLEAR).clicked() {
                session.clear_map();
            }
            let again = ui.button("Start again");
            if again.on_hover_text(START_AGAIN).clicked() {
                restart(session, options);
            }
        });
    }
    if there {
        ui.weak(format!("Saved map: {}", file.display()));
    }
    map_picture(ui, &mut nav.picture, session);
}

/// The most pixels along a side of a map's picture of the walls.
const MOST_PIXELS: f32 = 4096.0;

/// The walls of a map's picture as one image, drawn when the picture is
/// made: each frame then shows one image, not a square for every cell.
/// Shared by the Map tab and the Route tab.
#[derive(Default)]
pub(crate) struct Walls {
    texture: Option<egui::TextureHandle>,
    /// The size of the picture, in points, and the squares to draw in it:
    /// their middles from its top left corner, in points, and their side.
    /// Drawn into the image when it is shown next.
    due: Option<(egui::Vec2, Vec<egui::Pos2>, f32)>,
}

impl Walls {
    /// Squares of `side` points at `cells`, measured from the top left
    /// corner of a picture of `size` points, to draw when it shows next.
    /// The image of the picture before, if any, is drawn over.
    pub(crate) fn new(
        size: egui::Vec2,
        cells: Vec<egui::Pos2>,
        side: f32,
        before: Option<Walls>,
    ) -> Self {
        Self {
            texture: before.and_then(|b| b.texture),
            due: Some((size, cells, side)),
        }
    }

    /// Draws the image if it is due, and shows it in `rect`.
    pub(crate) fn paint(&mut self, painter: &egui::Painter, rect: egui::Rect) {
        self.prepare(painter.ctx());
        self.show(painter, rect);
    }

    /// Draws the image if it is due.
    pub(crate) fn prepare(&mut self, ctx: &egui::Context) {
        let Some((size, cells, side)) = self.due.take() else {
            return;
        };
        let image = walls_image(size, &cells, side, ctx.pixels_per_point());
        let options = egui::TextureOptions::NEAREST;
        match &mut self.texture {
            Some(texture) => texture.set(image, options),
            None => self.texture = Some(ctx.load_texture("map walls", image, options)),
        }
    }

    /// Shows the image in `rect`.
    pub(crate) fn show(&self, painter: &egui::Painter, rect: egui::Rect) {
        if let Some(texture) = &self.texture {
            let uv = egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
            painter.image(texture.id(), rect, uv, Color32::WHITE);
        }
    }
}

/// The walls' squares in an image with as many pixels as the screen has for
/// a picture of `size` points, at `ppp` pixels per point.
fn walls_image(size: egui::Vec2, cells: &[egui::Pos2], side: f32, ppp: f32) -> egui::ColorImage {
    let along = |points: f32| (points * ppp).clamp(1.0, MOST_PIXELS).ceil();
    let (w, h) = (along(size.x), along(size.y));
    // Pixels per point, as the image has them.
    let k = w / size.x.max(1.0);
    let mut pixels = vec![Color32::TRANSPARENT; w as usize * h as usize];
    let half = (side * k / 2.0).max(0.5);
    for c in cells {
        let (x, y) = (c.x * k, c.y * k);
        let x0 = (x - half).round().clamp(0.0, w) as usize;
        let x1 = (x + half).round().clamp(0.0, w) as usize;
        let y0 = (y - half).round().clamp(0.0, h) as usize;
        let y1 = (y + half).round().clamp(0.0, h) as usize;
        for row in y0..y1.max(y0 + 1).min(h as usize) {
            let start = row * w as usize;
            let end = x1.max(x0 + 1).min(w as usize);
            if x0 < end {
                pixels[start + x0..start + end].fill(WALL);
            }
        }
    }
    egui::ColorImage::new([w as usize, h as usize], pixels)
}

/// The map seen from above, kept until the map or the size of its room
/// changes.
struct Picture {
    /// The map that it shows, and the robot, by its number, that drew it.
    map: Arc<Vec<[f64; 2]>>,
    robot: usize,
    /// Where it is drawn, in points.
    rect: egui::Rect,
    built: Instant,
    /// The middle of the floor that it shows, in metres.
    middle: [f64; 2],
    /// Points per metre.
    scale: f32,
    walls: Walls,
}

impl Picture {
    /// Fits `map` into `rect`, with a metre to spare around it. The walls
    /// of `before` are drawn over.
    fn new(
        map: Arc<Vec<[f64; 2]>>,
        rect: egui::Rect,
        built: Instant,
        before: Option<Picture>,
    ) -> Self {
        let (mut low, mut high) = ([f64::MAX; 2], [f64::MIN; 2]);
        for &[x, y] in map.iter() {
            low = [low[0].min(x), low[1].min(y)];
            high = [high[0].max(x), high[1].max(y)];
        }
        if map.is_empty() {
            (low, high) = ([0.0; 2], [0.0; 2]);
        }
        let size = [high[0] - low[0] + 2.0, high[1] - low[1] + 2.0];
        let fit = |room: f32, metres: f64| room / metres as f32;
        let scale = fit(rect.width(), size[0]).min(fit(rect.height(), size[1]));
        let middle = [(low[0] + high[0]) / 2.0, (low[1] + high[1]) / 2.0];
        let mut picture = Self {
            map,
            robot: 0,
            rect,
            built,
            middle,
            scale,
            walls: Walls::default(),
        };
        let side = (CELL as f32 * scale).max(1.5);
        let from_corner = |p: &[f64; 2]| (picture.at(*p) - rect.min).to_pos2();
        let cells = picture.map.iter().map(from_corner).collect();
        let before = before.map(|b| b.walls);
        picture.walls = Walls::new(rect.size(), cells, side, before);
        picture
    }

    /// Where the point `[x, y]` of the floor is drawn, with x to the right
    /// and y up.
    fn at(&self, [x, y]: [f64; 2]) -> egui::Pos2 {
        let dx = (x - self.middle[0]) as f32 * self.scale;
        let dy = (y - self.middle[1]) as f32 * self.scale;
        self.rect.center() + egui::vec2(dx, -dy)
    }
}

/// The map that a picture shows, the size of its room, and when it was made.
type Shown<'a> = (&'a Arc<Vec<[f64; 2]>>, egui::Vec2, Instant);

/// Whether the picture must be made again: the map is another one, or the
/// size of the room for it changed. A map that grows is drawn again twice a
/// second at most, and one that was cleared at once. `kept` is the map that
/// the picture shows, the size of its room, and when it was made.
fn stale(
    kept: Option<Shown<'_>>,
    map: &Arc<Vec<[f64; 2]>>,
    rect: egui::Rect,
    now: Instant,
) -> bool {
    let Some((shown, room, built)) = kept else {
        return true;
    };
    if room != rect.size() {
        return true;
    }
    if Arc::ptr_eq(shown, map) {
        return false;
    }
    map.is_empty() || now.saturating_duration_since(built) >= REDRAW
}

/// The map from above, with the robot, the way it plans to go, its goal and
/// the places. Only the robot and its way are drawn anew each frame.
fn map_picture(ui: &mut egui::Ui, kept: &mut Option<Picture>, session: &Session) {
    let map = &session.view.map;
    if map.is_empty() {
        *kept = None;
        ui.weak(NO_MAP);
        return;
    }
    let width = ui.available_width().max(120.0);
    let size = egui::vec2(width, PICTURE_HEIGHT);
    let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    if !ui.is_rect_visible(rect) {
        return;
    }
    let now = Instant::now();
    // Another robot was chosen: its own map shows at once.
    let robot = session.chosen();
    let shown = kept.as_ref().filter(|p| p.robot == robot);
    let shown = shown.map(|p| (&p.map, p.rect.size(), p.built));
    if stale(shown, map, rect, now) {
        let mut picture = Picture::new(map.clone(), rect, now, kept.take());
        picture.robot = robot;
        *kept = Some(picture);
    }
    let Some(picture) = kept.as_mut() else {
        return;
    };
    // Scrolled: the same picture, somewhere else.
    picture.rect = rect;
    let painter = ui.painter_at(rect);
    let round = egui::CornerRadius::same(4);
    painter.rect_filled(rect, round, ui.visuals().extreme_bg_color);
    picture.walls.paint(&painter, rect);
    let picture = &*picture;
    let flat = |p: &[f64; 3]| picture.at([p[0], p[1]]);
    for pair in session.view.path.windows(2) {
        let line = [flat(&pair[0]), flat(&pair[1])];
        painter.line_segment(line, Stroke::new(2.0, PATH));
    }
    for place in &session.places {
        let at = picture.at([f64::from(place.at[0]), f64::from(place.at[1])]);
        painter.circle_filled(at, 3.5, SPOT);
    }
    if let Some(workings) = &session.view.workings {
        draw_workings(&painter, picture, workings);
    }
    if let Some(goal) = session.goal {
        painter.circle_stroke(flat(&goal.position), 6.0, Stroke::new(1.5, PATH));
    }
    if let Some(pose) = session.pose() {
        let at = flat(&pose.position);
        let (sin, cos) = (pose.yaw() as f32).sin_cos();
        painter.circle_filled(at, 5.0, ROBOT);
        let ahead = at + egui::vec2(cos, -sin) * 12.0;
        painter.line_segment([at, ahead], Stroke::new(2.0, ROBOT));
    }
}

/// What the methods of navigation tried, under the path: at most
/// `MOST_DRAWN` of each kind, spread over all of them.
fn draw_workings(painter: &egui::Painter, picture: &Picture, w: &Workings) {
    let every = |n: usize| n.div_ceil(MOST_DRAWN).max(1);
    for cell in w.expanded.iter().step_by(every(w.expanded.len())) {
        painter.circle_filled(picture.at(*cell), 1.0, TRIED);
    }
    let thin = Stroke::new(1.0, TRIED);
    for [from, to] in w.tree.iter().step_by(every(w.tree.len())) {
        painter.line_segment([picture.at(*from), picture.at(*to)], thin);
    }
    for (i, way) in w.trajectories.iter().enumerate() {
        let picked = w.chosen == Some(i);
        let stroke = if picked {
            Stroke::new(2.0, ROBOT)
        } else {
            thin
        };
        for pair in way.windows(2) {
            painter.line_segment([picture.at(pair[0]), picture.at(pair[1])], stroke);
        }
    }
    for p in w.particles.iter().step_by(every(w.particles.len())) {
        painter.circle_filled(picture.at([p[0], p[1]]), 1.5, SPOT);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_map_picture_is_made_again_only_when_needed() {
        let map = Arc::new(vec![[1.0, 2.0]]);
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(200.0, 100.0));
        let built = Instant::now();
        let (soon, later) = (built + Duration::from_millis(100), built + REDRAW);
        let kept = Some((&map, rect.size(), built));
        assert!(stale(None, &map, rect, soon));
        assert!(!stale(kept, &map, rect, later), "the same map");
        let grown = Arc::new(vec![[1.0, 2.0], [3.0, 4.0]]);
        assert!(!stale(kept, &grown, rect, soon), "twice a second at most");
        assert!(stale(kept, &grown, rect, later));
        let moved = rect.translate(egui::vec2(0.0, 30.0));
        assert!(!stale(kept, &map, moved, soon), "scrolled");
        let wider = egui::Rect::from_min_size(rect.min, egui::vec2(300.0, 100.0));
        assert!(stale(kept, &map, wider, soon));
        assert!(stale(kept, &Arc::new(Vec::new()), rect, soon), "cleared");
        let picture = Picture::new(grown.clone(), rect, built, None);
        assert!(grown.iter().all(|p| rect.contains(picture.at(*p))));
    }

    #[test]
    fn the_walls_are_drawn_into_one_image() {
        let size = egui::vec2(20.0, 10.0);
        let image = walls_image(size, &[egui::pos2(5.0, 5.0)], 2.0, 2.0);
        assert_eq!(image.size, [40, 20]);
        let at = |x: usize, y: usize| image.pixels[y * 40 + x];
        assert_eq!(at(10, 10), WALL);
        assert_eq!(at(30, 10), Color32::TRANSPARENT);
    }
}
