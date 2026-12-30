//! The windows around the 3D view. Each one docks to a side of the view,
//! splits the room with others, stacks with them as tabs, or floats. The
//! layout is kept in the data folder between runs. The 3D view is a tab too,
//! but it never closes.

use crate::Show;
use crate::graphs::Graphs;
use crate::panel::{MENU_HEIGHT, STATUS_HEIGHT};
use crate::shop::Shop;
use crate::voice::Voice;
use bevy::camera::Viewport;
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy_egui::{EguiContext, PrimaryEguiContext, egui};
use egui_dock::{
    DockArea, DockState, NodeIndex, Split, Style, Surface, TabPath, TabStyle, TabViewer,
};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

/// A window that docks.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
enum Tab {
    /// The 3D view. It cannot close.
    View,
    Program,
    Missions,
    Graphs,
    Robots,
    Displays,
    Sensors,
    Fit,
    /// The Mount window: everything fitted to the robot, in one tree.
    Rig,
    Properties,
    Voice,
    Faults,
    Terminal,
    Python,
    Navigation,
    /// Was a window of its own: now the Runs tab of the Navigation window.
    /// Kept so that older layout files still load: [`parse`] takes it out.
    Runs,
}

impl Tab {
    /// Every window that can close.
    const TOOLS: [Tab; 14] = [
        Tab::Program,
        Tab::Missions,
        Tab::Graphs,
        Tab::Robots,
        Tab::Displays,
        Tab::Sensors,
        Tab::Fit,
        Tab::Rig,
        Tab::Properties,
        Tab::Voice,
        Tab::Faults,
        Tab::Terminal,
        Tab::Python,
        Tab::Navigation,
    ];

    fn title(self) -> &'static str {
        match self {
            Tab::View => "3D view",
            Tab::Program => "Program",
            Tab::Missions => "AI missions",
            Tab::Graphs => "Graphs",
            Tab::Robots => "Get robots",
            Tab::Displays => "Displays",
            Tab::Sensors => "Sensors",
            Tab::Fit => "Choose sensors",
            Tab::Rig => crate::rig::TITLE,
            Tab::Properties => "Robot properties",
            Tab::Voice => "Voice",
            Tab::Faults => "Faults",
            Tab::Terminal => "Terminal",
            Tab::Python => "Python setup",
            Tab::Navigation => "Navigation",
            Tab::Runs => "Runs",
        }
    }

    /// Opens below the 3D view the first time, stacked with the others that
    /// do: programs, graphs, commands and the map need width more than
    /// height.
    fn below(self) -> bool {
        matches!(
            self,
            Tab::Program | Tab::Missions | Tab::Graphs | Tab::Terminal | Tab::Navigation
        )
    }

    /// Where it floats the first time, in `area`, as big as its window was
    /// before it could dock.
    fn first_rect(self, area: egui::Rect) -> egui::Rect {
        let (width, height) = match self {
            Tab::Program => (540.0, 560.0),
            Tab::Fit | Tab::Rig => (520.0, 560.0),
            Tab::Robots | Tab::Sensors | Tab::Missions | Tab::Navigation => (480.0, 540.0),
            Tab::Properties => (460.0, 560.0),
            Tab::Runs => (440.0, 560.0),
            Tab::Terminal => (640.0, 360.0),
            Tab::Python => (440.0, 520.0),
            Tab::Graphs | Tab::Voice => (420.0, 400.0),
            Tab::Displays | Tab::Faults | Tab::View => (340.0, 420.0),
        };
        // A little apart, so that windows that open together do not hide
        // each other.
        let step = 12.0 * f32::from(self as u8);
        let corner = area.min + egui::vec2(20.0 + step, 30.0 + step);
        egui::Rect::from_min_size(corner, egui::vec2(width, height))
    }
}

/// Whether the rest of the app wants the window open.
fn is_wanted(world: &World, tab: Tab) -> bool {
    let show = world.resource::<Show>();
    match tab {
        Tab::View => true,
        Tab::Program => show.program,
        Tab::Missions => show.missions,
        Tab::Graphs => world.resource::<Graphs>().open,
        Tab::Robots => world.resource::<Shop>().open,
        Tab::Displays => show.displays,
        Tab::Sensors => show.sensors,
        Tab::Fit => show.fit,
        Tab::Rig => show.rig,
        Tab::Properties => show.properties,
        Tab::Voice => world.resource::<Voice>().open,
        Tab::Faults => show.faults,
        Tab::Terminal => show.terminal,
        Tab::Python => show.python,
        Tab::Navigation => show.navigation,
        // A tab of the Navigation window now.
        Tab::Runs => false,
    }
}

/// Tells the rest of the app that the window is open or closed.
fn set_wanted(world: &mut World, tab: Tab, open: bool) {
    match tab {
        Tab::View => {}
        Tab::Graphs => world.resource_mut::<Graphs>().open = open,
        Tab::Robots => world.resource_mut::<Shop>().open = open,
        Tab::Voice => world.resource_mut::<Voice>().open = open,
        _ => {
            let mut show = world.resource_mut::<Show>();
            let flag = match tab {
                Tab::Program => &mut show.program,
                Tab::Missions => &mut show.missions,
                Tab::Displays => &mut show.displays,
                Tab::Sensors => &mut show.sensors,
                Tab::Fit => &mut show.fit,
                Tab::Rig => &mut show.rig,
                Tab::Properties => &mut show.properties,
                Tab::Faults => &mut show.faults,
                Tab::Terminal => &mut show.terminal,
                Tab::Python => &mut show.python,
                Tab::Navigation => &mut show.navigation,
                _ => return,
            };
            *flag = open;
        }
    }
}

/// A window's bit in a set of windows, such as the open ones.
fn bit(tab: Tab) -> u32 {
    1 << tab as u32
}

/// The open windows, as a set of [`bit`]s, which costs nothing to keep.
fn open_set(dock: &DockState<Tab>) -> u32 {
    let tabs = dock.iter_all_tabs();
    tabs.fold(0, |set, (_, tab)| set | bit(*tab))
}

/// What to open (true) and close (false), so that the `open` windows, a set
/// of [`bit`]s, are the wanted ones.
fn changes<const N: usize>(
    open: u32,
    wanted: [(Tab, bool); N],
) -> impl Iterator<Item = (Tab, bool)> {
    let differs = move |(tab, want): &(Tab, bool)| ((open & bit(*tab)) != 0) != *want;
    wanted.into_iter().filter(differs)
}

/// The windows that were closed: open before, and gone after, as sets of
/// [`bit`]s.
fn closed(before: u32, after: u32) -> impl Iterator<Item = Tab> {
    let gone = move |tab: &Tab| (before & !after & bit(*tab)) != 0;
    Tab::TOOLS.into_iter().filter(gone)
}

/// Where a window was, to open it there again.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
enum Place {
    /// Stacked as a tab with this other window.
    With(Tab),
    /// Docked on this side of the 3D view, which kept this share of the room.
    Beside(Side, f32),
    /// Floating here.
    Floating(egui::Rect),
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
enum Side {
    Left,
    Right,
    Above,
    Below,
}

impl Side {
    fn split(self) -> Split {
        match self {
            Side::Left => Split::Left,
            Side::Right => Split::Right,
            Side::Above => Split::Above,
            Side::Below => Split::Below,
        }
    }
}

/// What the layout file holds.
#[derive(Serialize, Deserialize)]
struct Layout {
    dock: DockState<Tab>,
    /// Where each window was last, to open it there again after it closed.
    places: Vec<(Tab, Place)>,
}

impl Default for Layout {
    /// The 3D view alone.
    fn default() -> Self {
        Self {
            dock: DockState::new(vec![Tab::View]),
            places: Vec::new(),
        }
    }
}

/// The layout in `text`, if it is whole and has the 3D view once, in the main
/// window.
fn parse(text: &str) -> Option<Layout> {
    let mut layout: Layout = serde_json::from_str(text).ok()?;
    // Runs was a window of its own once: it is a tab of Navigation now.
    if let Some(path) = layout.dock.find_tab(&Tab::Runs) {
        layout.dock.remove_tab(path);
    }
    layout.places.retain(|(tab, _)| *tab != Tab::Runs);
    let tabs = open_tabs(&layout.dock);
    let once = (tabs.iter().enumerate()).all(|(i, tab)| !tabs[..i].contains(tab));
    let view = layout.dock.find_main_surface_tab(&Tab::View).is_some();
    (once && view).then_some(layout)
}

fn open_tabs(dock: &DockState<Tab>) -> Vec<Tab> {
    dock.iter_all_tabs().map(|(_, tab)| *tab).collect()
}

/// Places that were never drawn are infinite, which JSON cannot hold.
fn finite(dock: &mut DockState<Tab>) {
    for (_, node) in dock.iter_all_nodes_mut() {
        if node.rect().is_some_and(|rect| !rect.is_finite()) {
            node.set_rect(egui::Rect::ZERO);
        }
        if let Some(leaf) = node.get_leaf_mut()
            && !leaf.viewport.is_finite()
        {
            leaf.viewport = egui::Rect::ZERO;
        }
    }
}

/// Where the window at `path` is now.
fn place(dock: &DockState<Tab>, path: TabPath) -> Option<Place> {
    let leaf = dock.leaf(path.node_path()).ok()?;
    let tab = leaf.tabs.get(path.tab.0)?;
    if let Some(other) = leaf.tabs.iter().find(|other| *other != tab) {
        return Some(Place::With(*other));
    }
    if let Some(Surface::Window(_, window)) = dock.get_surface(path.surface) {
        let rect = window.rect();
        return rect.is_finite().then_some(Place::Floating(rect));
    }
    let (node, _) = dock.find_main_surface_tab(&Tab::View)?;
    let view = dock.main_surface()[node].rect()?;
    beside(view, leaf.rect)
}

/// The side of the 3D view that `rect` is on, and the share of the room that
/// the view keeps.
fn beside(view: egui::Rect, rect: egui::Rect) -> Option<Place> {
    if !view.is_positive() || !rect.is_positive() {
        return None;
    }
    let share = |kept: f32, given: f32| (kept / (kept + given)).clamp(0.2, 0.9);
    let (side, kept) = if rect.min.y >= view.max.y - 1.0 {
        (Side::Below, share(view.height(), rect.height()))
    } else if rect.max.y <= view.min.y + 1.0 {
        (Side::Above, share(view.height(), rect.height()))
    } else if rect.min.x >= view.max.x - 1.0 {
        (Side::Right, share(view.width(), rect.width()))
    } else if rect.max.x <= view.min.x + 1.0 {
        (Side::Left, share(view.width(), rect.width()))
    } else {
        return None;
    };
    Some(Place::Beside(side, kept))
}

/// Where `tab` goes the first time: programs and graphs below the 3D view,
/// with each other, and the rest floats.
fn first_place(dock: &DockState<Tab>, tab: Tab, area: egui::Rect) -> Place {
    if !tab.below() {
        return Place::Floating(tab.first_rect(area));
    }
    let tabs = open_tabs(dock);
    match tabs.iter().find(|other| **other != tab && other.below()) {
        Some(other) => Place::With(*other),
        None => Place::Beside(Side::Below, 0.62),
    }
}

fn put(dock: &mut DockState<Tab>, tab: Tab, place: Place) {
    match place {
        Place::With(other) => match dock.find_tab(&other) {
            Some(path) => dock[path.node_path()].append_tab(tab),
            None => dock.push_to_first_leaf(tab),
        },
        Place::Beside(side, kept) => {
            let view = dock.find_main_surface_tab(&Tab::View);
            let node = view.map_or(NodeIndex::root(), |(node, _)| node);
            let kept = kept.clamp(0.1, 0.9);
            dock.main_surface_mut()
                .split_tabs(node, side.split(), kept, vec![tab]);
        }
        Place::Floating(rect) => {
            let surface = dock.add_window(vec![tab]);
            if let Some(window) = dock.get_window_state_mut(surface) {
                window.set_position(rect.min).set_size(rect.size());
            }
        }
    }
}

/// Where the 3D view shows, if it is the tab in front.
fn front_view(dock: &DockState<Tab>) -> Option<egui::Rect> {
    let (node, _) = dock.find_main_surface_tab(&Tab::View)?;
    let leaf = dock.main_surface()[node].get_leaf()?;
    let front = leaf.tabs.get(leaf.active.0) == Some(&Tab::View);
    (front && !leaf.collapsed && leaf.viewport.is_positive()).then_some(leaf.viewport)
}

/// The layout file, in the data folder.
const FILE: &str = "layout.json";

/// Set from the View menu.
static RESET: AtomicBool = AtomicBool::new(false);

/// Puts every window back where it opens the first time.
pub fn reset_layout() {
    RESET.store(true, Ordering::Relaxed);
}

/// Where the 3D view shows, for the buttons over it. None while another tab
/// is in front of it.
pub fn view_rect(ctx: &egui::Context) -> Option<egui::Rect> {
    ctx.data(|d| d.get_temp(egui::Id::new(VIEW)))
}

const VIEW: &str = "3D view";
/// Where the menu finds the open windows, by their titles, and asks for one
/// in front.
const OPEN: &str = "open windows";
const FRONT: &str = "window to the front";

/// The titles of the open windows, the 3D view first.
pub fn open_windows(ctx: &egui::Context) -> Vec<&'static str> {
    let open = ctx.data(|d| d.get_temp::<Vec<&'static str>>(egui::Id::new(OPEN)));
    open.unwrap_or_default()
}

/// Brings the window of this title to the front, at the next frame: a
/// docked one's tab above the others in its place, with the focus, and a
/// floating one above the other windows. Windows that do not dock, such as
/// Settings, come to the front by their title, or the id they were given
/// instead. A window that opens in the same frame comes to the front too.
pub fn bring_to_front(ctx: &egui::Context, title: &'static str) {
    ctx.data_mut(|d| d.insert_temp(egui::Id::new(FRONT), title));
}

/// Shows the window that does not dock, of this title or id, above the
/// others. egui names a window by its title, as `Id::new(title)`, unless it
/// was given an id.
fn window_to_front(ctx: &egui::Context, title: &str) {
    let id = egui::Id::new(title);
    ctx.move_to_top(egui::LayerId::new(egui::Order::Middle, id));
}

#[derive(Resource)]
pub struct Dock {
    layout: Layout,
    /// None for pictures: their windows float over the whole view, as before
    /// windows could dock, and nothing is kept.
    file: Option<PathBuf>,
    /// The file as it was written last, so that only changes are written.
    saved: String,
    /// When the layout was last compared with the file.
    checked: Instant,
    /// The windows of the layout were opened, at the start.
    started: bool,
    /// Where the 3D view shows, in points. None while another tab is in
    /// front of it.
    view: Option<egui::Rect>,
    /// The open windows after the last frame, as a set of [`bit`]s.
    tabs: u32,
    /// The open windows that the menu was told of, as a set of [`bit`]s.
    listed: Option<u32>,
    /// The layout changed since it was last compared with the file.
    changed: bool,
}

impl Dock {
    /// The layout kept in the data `folder`, or the first one.
    pub fn new(folder: &Path, picture: bool) -> Self {
        let file = (!picture).then(|| folder.join(FILE));
        let saved = (file.as_ref())
            .and_then(|file| std::fs::read_to_string(file).ok())
            .unwrap_or_default();
        Self {
            layout: parse(&saved).unwrap_or_default(),
            file,
            saved,
            checked: Instant::now(),
            started: false,
            view: None,
            tabs: 0,
            listed: None,
            changed: false,
        }
    }

    /// Notes where each open window is, to open it there again after it
    /// closed.
    fn remember(&mut self) {
        let dock = &self.layout.dock;
        let found: Vec<(Tab, Place)> = (dock.iter_all_tabs())
            .filter(|(_, tab)| **tab != Tab::View)
            .filter_map(|(path, tab)| Some((*tab, place(dock, path)?)))
            .collect();
        for (tab, place) in found {
            let places = &mut self.layout.places;
            match places.iter_mut().find(|(known, _)| *known == tab) {
                Some(known) => known.1 = place,
                None => places.push((tab, place)),
            }
        }
    }

    /// Opens `tab` where it was last, or where it goes the first time, and
    /// brings it to the front.
    fn open(&mut self, tab: Tab, area: egui::Rect) {
        let dock = &mut self.layout.dock;
        let places = &self.layout.places;
        let last = (places.iter()).find_map(|(known, place)| (*known == tab).then_some(*place));
        let last = match last {
            Some(Place::With(other)) if dock.find_tab(&other).is_none() => None,
            last => last,
        };
        let place = last.unwrap_or_else(|| first_place(dock, tab, area));
        put(dock, tab, place);
        self.front(tab, None);
    }

    /// Shows `tab` above the others in its place, and, floating, its window
    /// above the other windows.
    fn front(&mut self, tab: Tab, ctx: Option<&egui::Context>) {
        let dock = &mut self.layout.dock;
        let Some(path) = dock.find_tab(&tab) else {
            return;
        };
        let _ = dock.set_active_tab(path);
        dock.set_focused_node_and_surface(path.node_path());
        self.changed = true;
        let floating = !path.surface.is_main();
        if let Some(ctx) = ctx.filter(|_| floating) {
            // As egui_dock names its windows.
            let id = egui::Id::new(format!("window {:?}", path.surface));
            ctx.move_to_top(egui::LayerId::new(egui::Order::Middle, id));
        }
    }

    /// Opens the windows that the rest of the app wants, and closes the
    /// others.
    fn sync(&mut self, world: &mut World, area: egui::Rect) {
        let wanted = Tab::TOOLS.map(|tab| (tab, is_wanted(world, tab)));
        for (tab, open) in changes(open_set(&self.layout.dock), wanted) {
            if open {
                self.open(tab, area);
            } else if let Some(path) = self.layout.dock.find_tab(&tab) {
                self.layout.dock.remove_tab(path);
            }
        }
    }

    /// Shows the docked and floating windows in `area`. Returns where the 3D
    /// view shows, if it is in front.
    fn show(
        &mut self,
        world: &mut World,
        ctx: &egui::Context,
        area: egui::Rect,
    ) -> Option<egui::Rect> {
        let before = open_set(&self.layout.dock);
        let builder = egui::UiBuilder::new()
            .layer_id(egui::LayerId::background())
            .max_rect(area);
        let mut ui = egui::Ui::new(ctx.clone(), egui::Id::new("dock area"), builder);
        // As the panel on the left looks.
        let mut style = Style::from_egui(ui.style());
        style.tab.tab_body.bg_fill = ui.visuals().panel_fill;
        let mut viewer = Viewer {
            world: &mut *world,
            moved: false,
        };
        DockArea::new(&mut self.layout.dock)
            .style(style)
            .show_inside(&mut ui, &mut viewer);
        let moved = viewer.moved;
        let after = open_set(&self.layout.dock);
        for tab in closed(before, after) {
            set_wanted(world, tab, false);
        }
        // Where the windows are is noted only when the layout may have
        // changed: a window moved or grew, one opened or closed, or a click
        // or a drop on a tab.
        let released = ctx.input(|i| i.pointer.any_released());
        if moved || released || after != self.tabs {
            self.remember();
            self.changed = true;
        }
        self.tabs = after;
        front_view(&self.layout.dock)
    }

    /// Writes the layout if it changed.
    fn write(&mut self) {
        let Some(file) = &self.file else {
            return;
        };
        finite(&mut self.layout.dock);
        let Ok(text) = serde_json::to_string(&self.layout) else {
            return;
        };
        if text != self.saved {
            if let Err(e) = crate::files::write_atomic(file, &text) {
                warn!("The layout could not be saved in {}: {e}", file.display());
            }
            self.saved = text;
        }
    }
}

/// The room right of the panel, between the menu bar and the status bar.
fn area(ctx: &egui::Context) -> egui::Rect {
    let all = ctx.viewport_rect();
    let left = crate::panel::panel_edge(ctx);
    let min = egui::pos2(left, all.min.y + MENU_HEIGHT);
    let max = all.max - egui::vec2(0.0, STATUS_HEIGHT);
    egui::Rect::from_min_max(min, max.max(min))
}

/// Shows the windows, docked or floating, and draws the 3D view in its tab.
/// Opens and closes the windows as the rest of the app wants them.
pub fn dock(world: &mut World) {
    let mut contexts = world.query_filtered::<&mut EguiContext, With<PrimaryEguiContext>>();
    let Ok(mut context) = contexts.single_mut(world) else {
        return;
    };
    let ctx = context.get_mut().clone();
    let Some(mut dock) = world.remove_resource::<Dock>() else {
        return;
    };
    let area = area(&ctx);
    let front = ctx.data_mut(|d| d.remove_temp::<&'static str>(egui::Id::new(FRONT)));
    if dock.file.is_none() {
        // Pictures: the windows float, and the view has all the room.
        float(world, &ctx, area);
        dock.view = Some(area);
    } else {
        if RESET.swap(false, Ordering::Relaxed) {
            dock.layout = Layout::default();
            dock.changed = true;
        }
        if !dock.started {
            dock.started = true;
            for tab in open_tabs(&dock.layout.dock) {
                set_wanted(world, tab, true);
            }
        }
        dock.sync(world, area);
        let all = std::iter::once(Tab::View).chain(Tab::TOOLS);
        if let Some(title) = front {
            match all.clone().find(|t| t.title() == title) {
                Some(tab) => dock.front(tab, Some(&ctx)),
                None => window_to_front(&ctx, title),
            }
        }
        // None while another tab is in front of the 3D view, so that the
        // mouse over that tab does not reach the view.
        dock.view = if area.is_positive() {
            dock.show(world, &ctx, area)
        } else {
            None
        };
        // The menu's list of open windows, made again when they change.
        let open = open_set(&dock.layout.dock);
        if dock.listed != Some(open) {
            dock.listed = Some(open);
            let shown = |tab: &Tab| (open & bit(*tab)) != 0;
            let titles: Vec<&'static str> = all.filter(shown).map(Tab::title).collect();
            ctx.data_mut(|d| d.insert_temp(egui::Id::new(OPEN), titles));
        }
        let quiet = !ctx.input(|i| i.pointer.any_down());
        if quiet && dock.changed && dock.checked.elapsed() > Duration::from_secs(1) {
            dock.checked = Instant::now();
            dock.changed = false;
            dock.write();
        }
    }
    let key = egui::Id::new(VIEW);
    ctx.data_mut(|d| match dock.view {
        Some(view) => {
            d.insert_temp(key, view);
        }
        None => d.remove::<egui::Rect>(key),
    });
    place_camera(world, dock.view, ctx.pixels_per_point());
    world.insert_resource(dock);
}

/// Saves the layout when the app quits.
pub fn keep(mut dock: ResMut<Dock>, mut exits: MessageReader<AppExit>) {
    if exits.read().next().is_some() {
        dock.write();
    }
}

/// For pictures: the windows float over the view, as before they could dock.
fn float(world: &mut World, ctx: &egui::Context, area: egui::Rect) {
    for tab in Tab::TOOLS {
        if !is_wanted(world, tab) {
            continue;
        }
        let rect = tab.first_rect(area);
        let mut open = true;
        egui::Window::new(tab.title())
            .id(egui::Id::new(("float", tab)))
            .open(&mut open)
            .default_pos(rect.min)
            .default_width(rect.width())
            .show(ctx, |ui| body(world, tab, ui));
        if !open {
            set_wanted(world, tab, false);
        }
    }
}

/// Draws the 3D view in `rect`, in points of `scale` pixels. Without a rect,
/// another tab is in front of the view: the camera stops drawing, and its
/// viewport shrinks to one pixel in the window's corner, under the menu bar,
/// so that clicks, drags and the wheel over the tab in front do not reach the
/// view.
fn place_camera(world: &mut World, rect: Option<egui::Rect>, scale: f32) {
    let mut windows = world.query_filtered::<&Window, With<PrimaryWindow>>();
    let Ok(window) = windows.single(world) else {
        return;
    };
    let size = UVec2::new(window.physical_width(), window.physical_height());
    let pixels = |p: egui::Pos2| (Vec2::new(p.x, p.y) * scale).round().as_uvec2().min(size);
    let area = match rect {
        Some(rect) => {
            let (corner, end) = (pixels(rect.min), pixels(rect.max));
            if end.x > corner.x + 8 && end.y > corner.y + 8 {
                Some((corner, end - corner))
            } else {
                None
            }
        }
        None => Some((UVec2::ZERO, UVec2::ONE)),
    };
    let active = rect.is_some();
    let mut cameras = world.query_filtered::<&mut Camera, With<Camera3d>>();
    let Ok(mut camera) = cameras.single_mut(world) else {
        return;
    };
    if camera.is_active != active {
        camera.is_active = active;
    }
    let shown = camera.viewport.as_ref();
    if shown.map(|v| (v.physical_position, v.physical_size)) != area {
        camera.viewport = area.map(|(corner, size)| Viewport {
            physical_position: corner,
            physical_size: size,
            ..default()
        });
    }
}

/// Shows the tabs: the 3D view's body is left empty, so that the view shows
/// through, and each window's body is a system.
struct Viewer<'w> {
    world: &'w mut World,
    /// A window moved or changed its size.
    moved: bool,
}

impl TabViewer for Viewer<'_> {
    type Tab = Tab;

    fn id(&mut self, tab: &mut Tab) -> egui::Id {
        egui::Id::new(("dock", *tab))
    }

    fn title(&mut self, tab: &mut Tab) -> egui::WidgetText {
        tab.title().into()
    }

    fn ui(&mut self, ui: &mut egui::Ui, tab: &mut Tab) {
        body(self.world, *tab, ui);
    }

    fn on_rect_changed(&mut self, _tab: &mut Tab) {
        self.moved = true;
    }

    fn is_closeable(&self, tab: &Tab) -> bool {
        *tab != Tab::View
    }

    fn allowed_in_windows(&self, tab: &mut Tab) -> bool {
        *tab != Tab::View
    }

    fn clear_background(&self, tab: &Tab) -> bool {
        *tab != Tab::View
    }

    fn scroll_bars(&self, tab: &Tab) -> [bool; 2] {
        [*tab != Tab::View; 2]
    }

    fn tab_style_override(&self, tab: &Tab, global: &TabStyle) -> Option<TabStyle> {
        (*tab == Tab::View).then(|| {
            let mut style = global.clone();
            style.tab_body.inner_margin = egui::Margin::ZERO;
            style.tab_body.stroke = egui::Stroke::NONE;
            style
        })
    }
}

/// Runs the system that shows the body of `tab`.
fn body(world: &mut World, tab: Tab, ui: &mut egui::Ui) {
    let shown = match tab {
        Tab::View => return,
        Tab::Program => world.run_system_cached_with(crate::programs::tab, ui),
        Tab::Missions => world.run_system_cached_with(crate::missions::tab, ui),
        Tab::Graphs => world.run_system_cached_with(crate::graphs::tab, ui),
        Tab::Robots => world.run_system_cached_with(crate::shop::tab, ui),
        Tab::Displays => world.run_system_cached_with(crate::displays::tab, ui),
        Tab::Sensors => world.run_system_cached_with(crate::sensors::tab, ui),
        Tab::Fit => world.run_system_cached_with(crate::fit::tab, ui),
        Tab::Rig => world.run_system_cached_with(crate::rig::tab, ui),
        Tab::Properties => world.run_system_cached_with(crate::properties::tab, ui),
        Tab::Voice => world.run_system_cached_with(crate::voice::tab, ui),
        Tab::Faults => world.run_system_cached_with(crate::panel::faults_tab, ui),
        Tab::Terminal => world.run_system_cached_with(crate::terminal::tab, ui),
        Tab::Python => world.run_system_cached_with(crate::pyenv::tab, ui),
        Tab::Navigation => world.run_system_cached_with(crate::navigation::tab, ui),
        // A tab of the Navigation window now.
        Tab::Runs => return,
    };
    if let Err(e) = shown {
        warn!("The {} window could not be shown: {e}", tab.title());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn area() -> egui::Rect {
        rect(310.0, 30.0, 1280.0, 770.0)
    }

    fn rect(x0: f32, y0: f32, x1: f32, y1: f32) -> egui::Rect {
        egui::Rect::from_min_max(egui::pos2(x0, y0), egui::pos2(x1, y1))
    }

    #[test]
    fn the_first_layout_is_the_view_alone() {
        let layout = Layout::default();
        assert_eq!(open_tabs(&layout.dock), [Tab::View]);
        assert!(layout.places.is_empty());
    }

    #[test]
    fn programs_and_graphs_open_below_the_view_together() {
        let mut dock = DockState::new(vec![Tab::View]);
        let place = first_place(&dock, Tab::Program, area());
        assert_eq!(place, Place::Beside(Side::Below, 0.62));
        put(&mut dock, Tab::Program, place);
        let graphs = first_place(&dock, Tab::Graphs, area());
        assert_eq!(graphs, Place::With(Tab::Program));
        put(&mut dock, Tab::Graphs, graphs);
        let leaf = |tab| dock.find_tab(&tab).map(TabPath::node_path);
        assert_eq!(leaf(Tab::Graphs), leaf(Tab::Program));
        let sensors = first_place(&dock, Tab::Sensors, area());
        assert!(matches!(sensors, Place::Floating(rect) if area().contains(rect.min)));
    }

    #[test]
    fn layouts_survive_the_file() {
        let mut layout = Layout::default();
        let below = Place::Beside(Side::Below, 0.6);
        put(&mut layout.dock, Tab::Program, below);
        put(&mut layout.dock, Tab::Graphs, Place::With(Tab::Program));
        let rect = egui::Rect::from_min_size(egui::pos2(400.0, 80.0), egui::vec2(300.0, 200.0));
        put(&mut layout.dock, Tab::Sensors, Place::Floating(rect));
        let right = Place::Beside(Side::Right, 0.7);
        layout.places.push((Tab::Robots, right));
        finite(&mut layout.dock);
        let text = serde_json::to_string(&layout).unwrap();
        let back = parse(&text).expect("the layout is read back");
        assert_eq!(open_tabs(&back.dock), open_tabs(&layout.dock));
        assert_eq!(back.places, layout.places);
        let leaf = |tab| back.dock.find_tab(&tab).map(TabPath::node_path);
        assert_eq!(leaf(Tab::Graphs), leaf(Tab::Program));
        let sensors = back.dock.find_tab(&Tab::Sensors).unwrap();
        assert!(!sensors.surface.is_main());
    }

    #[test]
    fn broken_layouts_are_not_used() {
        assert!(parse("").is_none());
        assert!(parse("{\"dock\": 1}").is_none());
        let layout = Layout {
            dock: DockState::new(vec![Tab::Program]),
            places: Vec::new(),
        };
        let text = serde_json::to_string(&layout).unwrap();
        assert!(parse(&text).is_none(), "it has no 3D view");
        let twice = Layout {
            dock: DockState::new(vec![Tab::View, Tab::View]),
            places: Vec::new(),
        };
        assert!(parse(&serde_json::to_string(&twice).unwrap()).is_none());
    }

    #[test]
    fn an_old_runs_window_is_taken_out_of_the_layout() {
        let mut layout = Layout::default();
        put(&mut layout.dock, Tab::Runs, Place::Beside(Side::Right, 0.7));
        layout.places.push((Tab::Runs, Place::With(Tab::View)));
        finite(&mut layout.dock);
        let text = serde_json::to_string(&layout).unwrap();
        let back = parse(&text).expect("an old layout still loads");
        assert_eq!(open_tabs(&back.dock), [Tab::View]);
        assert!(back.places.is_empty());
    }

    #[test]
    fn flags_open_and_close_windows() {
        let open = [Tab::View, Tab::Program, Tab::Graphs];
        let wanted = [
            (Tab::Program, true),
            (Tab::Graphs, false),
            (Tab::Sensors, true),
            (Tab::Voice, false),
        ];
        let expected = [(Tab::Graphs, false), (Tab::Sensors, true)];
        let open = open.into_iter().fold(0, |set, tab| set | bit(tab));
        assert_eq!(changes(open, wanted).collect::<Vec<_>>(), expected);
        let after = bit(Tab::View) | bit(Tab::Graphs);
        assert_eq!(closed(open, after).collect::<Vec<_>>(), [Tab::Program]);
        assert!(changes(open, [(Tab::Program, true)]).next().is_none());
    }

    #[test]
    fn windows_remember_the_side_they_were_on() {
        let view = rect(310.0, 30.0, 1280.0, 500.0);
        let below = beside(view, rect(310.0, 500.0, 1280.0, 770.0));
        assert_eq!(below, Some(Place::Beside(Side::Below, 470.0 / 740.0)));
        let view = rect(310.0, 30.0, 1000.0, 500.0);
        let right = beside(view, rect(1000.0, 30.0, 1280.0, 500.0));
        assert_eq!(right, Some(Place::Beside(Side::Right, 690.0 / 970.0)));
        assert_eq!(beside(view, view), None);
    }
}
