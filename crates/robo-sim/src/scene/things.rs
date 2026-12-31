//! Things in a scene that robots work with, for inspection and mobile
//! manipulation: doors, drawers, valves, gauges, buttons, conveyors and
//! lifts, and stairs, ramps, trigger zones, charging docks and lights. Only
//! simulated when a scene has them.

use super::physics::Names;
use super::{Scene, is_false, is_one, is_zero, list, numbers, one, positive};
use crate::Simulation;
use crate::robots::Colors;
use anyhow::{Context, bail, ensure};
use rapier3d::prelude::*;
use robo_msgs::Camera;
use serde::{Deserialize, Serialize};
use std::f32::consts::{FRAC_PI_2, PI, TAU};

/// A hinged door with a handle on both sides. A robot opens it by pushing
/// it, or an arm by pulling its handle; programs, buttons and trigger zones
/// open it too.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Door {
    pub name: String,
    /// Its hinge: x and y on the floor.
    pub at: [f32; 2],
    /// The way the shut door goes from its hinge, in degrees: 0 along x.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub yaw: f32,
    #[serde(default = "door_width")]
    pub width: f32,
    #[serde(default = "door_height")]
    pub height: f32,
    /// How far it opens, in degrees: to the left of `yaw` when more than 0,
    /// to the right when less.
    #[serde(default = "quarter")]
    pub swing: f32,
    /// It stays shut until a program, a button or a trigger zone opens it,
    /// and locks again when it is shut.
    #[serde(default, skip_serializing_if = "is_false")]
    pub latched: bool,
    /// It starts open.
    #[serde(default, skip_serializing_if = "is_false")]
    pub open: bool,
    pub color: Option<[f32; 3]>,
}

/// A drawer in a small cabinet of its own, with a handle in front.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Drawer {
    pub name: String,
    /// The middle of its front, while it is shut: x, y and z.
    pub at: [f32; 3],
    /// The way it pulls out, in degrees.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub yaw: f32,
    /// Its depth, width and height, in metres.
    #[serde(default = "drawer_size")]
    pub size: [f32; 3],
    /// How far it pulls out, in metres.
    #[serde(default = "drawer_travel")]
    pub travel: f32,
    pub color: Option<[f32; 3]>,
}

/// A hand wheel that turns, as on a pipe. Programs and gauges read how far
/// it is turned.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Valve {
    pub name: String,
    /// The middle of its wheel.
    pub at: [f32; 3],
    /// The way the wheel faces, in degrees: its axle points this way.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub yaw: f32,
    #[serde(default = "valve_radius")]
    pub radius: f32,
    /// How far it turns from shut to open, in whole turns.
    #[serde(default = "one", skip_serializing_if = "is_one")]
    pub turns: f32,
    pub color: Option<[f32; 3]>,
}

/// A dial with a needle that a camera can read. It shows the turn of a
/// valve, or a value that a program sets.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Gauge {
    pub name: String,
    /// The middle of its dial.
    pub at: [f32; 3],
    /// The way it faces, in degrees.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub yaw: f32,
    #[serde(default = "gauge_radius")]
    pub radius: f32,
    /// The values at the ends of its dial.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub min: f32,
    #[serde(default = "ten")]
    pub max: f32,
    /// What its values are, such as "bar", for people to read.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub unit: String,
    /// What it shows at the start.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub value: f32,
    /// The valve that it shows: `min` while it is shut, `max` when it is
    /// open all the way.
    pub follows: Option<String>,
}

/// A push button on a wall or a post, pressed by touching it.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Button {
    pub name: String,
    /// The middle of its face.
    pub at: [f32; 3],
    /// The way it faces, in degrees.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub yaw: f32,
    /// A switch: each press turns it on or off. Without it, it is on while
    /// it is pressed.
    #[serde(default, skip_serializing_if = "is_false")]
    pub toggle: bool,
    /// The door that a press opens; a switch turned off shuts it.
    pub opens: Option<String>,
    /// The conveyor that a press starts; a switch turned off stops it.
    pub starts: Option<String>,
    /// The lift that a press calls: it goes to its next stop.
    pub lift: Option<String>,
    pub color: Option<[f32; 3]>,
}

/// A belt that moves what is on it.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Conveyor {
    pub name: String,
    /// Its middle: x and y.
    pub at: [f32; 2],
    /// The way it moves things, in degrees.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub yaw: f32,
    /// Its length, its width and the height of its top, in metres.
    #[serde(default = "belt_size")]
    pub size: [f32; 3],
    /// In m/s; less than 0 runs it backwards.
    #[serde(default = "belt_speed")]
    pub speed: f32,
    /// It runs from the start. Without it, a program, a button or a trigger
    /// zone starts it.
    #[serde(default = "yes")]
    pub running: bool,
}

/// A platform that goes up and down between its stops, called by a button
/// or a program.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Lift {
    pub name: String,
    /// Its middle: x and y.
    pub at: [f32; 2],
    #[serde(default, skip_serializing_if = "is_zero")]
    pub yaw: f32,
    /// Its length and width, in metres.
    #[serde(default = "lift_size")]
    pub size: [f32; 2],
    /// The heights of its floor where it stops, in metres; it starts at the
    /// first.
    #[serde(default = "lift_stops")]
    pub stops: Vec<f32>,
    /// In m/s.
    #[serde(default = "lift_speed")]
    pub speed: f32,
}

/// Steps up.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Stairs {
    /// The middle of its lowest edge, on the floor: x and y.
    pub at: [f32; 2],
    /// The way up, in degrees.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub yaw: f32,
    #[serde(default = "five")]
    pub steps: u32,
    /// How high each step is, and how deep, in metres.
    #[serde(default = "rise")]
    pub rise: f32,
    #[serde(default = "run")]
    pub run: f32,
    #[serde(default = "one")]
    pub width: f32,
    pub color: Option<[f32; 3]>,
}

/// A solid slope up.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Ramp {
    /// The middle of its low edge, on the floor: x and y.
    pub at: [f32; 2],
    /// The way up, in degrees.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub yaw: f32,
    /// How far it goes along the floor, and how wide it is, in metres.
    #[serde(default = "two")]
    pub length: f32,
    #[serde(default = "one")]
    pub width: f32,
    /// How high its top end is, in metres.
    #[serde(default = "ramp_height")]
    pub height: f32,
    pub color: Option<[f32; 3]>,
}

/// An area on the floor that does something when a robot goes into it.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Trigger {
    pub name: String,
    /// Its middle: x and y.
    pub at: [f32; 2],
    /// Its length along x, and its width along y.
    #[serde(default = "trigger_size")]
    pub size: [f32; 2],
    /// The door that it opens.
    pub opens: Option<String>,
    /// The conveyor that it starts.
    pub starts: Option<String>,
    /// The lift that it calls.
    pub lift: Option<String>,
}

/// A charging dock: a pad on the floor with a charger at its far end. A
/// robot with a battery whose middle stands on the pad charges.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Dock {
    pub name: String,
    /// The pad's middle: x and y.
    pub at: [f32; 2],
    /// The way to the charger, which a robot on it faces, in degrees.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub yaw: f32,
    /// How fast it charges, in watts.
    #[serde(default = "dock_power")]
    pub power: f32,
    /// The pad's length towards the charger, and its width, in metres.
    #[serde(default = "dock_size")]
    pub size: [f32; 2],
}

/// The sun at a time of day, or a lamp. Without any, it is day indoors.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SceneLight {
    /// The sun, at this time of day: hours from 0 to 24, 12 at noon.
    pub sun: Option<f32>,
    /// A lamp, here: x, y and z.
    pub at: Option<[f32; 3]>,
    /// A lamp's colour: red, green and blue, each from 0 to 1. White if not
    /// given.
    pub color: Option<[f32; 3]>,
    /// How bright it is: 1 as usual.
    #[serde(default = "one", skip_serializing_if = "is_one")]
    pub power: f32,
    /// How far a lamp's light reaches, in metres.
    #[serde(default = "lamp_range")]
    pub range: f32,
}

fn door_width() -> f32 {
    0.9
}

fn door_height() -> f32 {
    2.0
}

fn quarter() -> f32 {
    90.0
}

fn drawer_size() -> [f32; 3] {
    [0.45, 0.5, 0.15]
}

fn drawer_travel() -> f32 {
    0.35
}

fn valve_radius() -> f32 {
    0.15
}

fn gauge_radius() -> f32 {
    0.12
}

fn ten() -> f32 {
    10.0
}

fn belt_size() -> [f32; 3] {
    [2.0, 0.5, 0.75]
}

fn belt_speed() -> f32 {
    0.3
}

fn yes() -> bool {
    true
}

fn lift_size() -> [f32; 2] {
    [1.2, 1.2]
}

fn lift_stops() -> Vec<f32> {
    vec![0.0, 1.0]
}

fn lift_speed() -> f32 {
    0.25
}

fn five() -> u32 {
    5
}

fn rise() -> f32 {
    0.17
}

fn run() -> f32 {
    0.28
}

fn two() -> f32 {
    2.0
}

fn ramp_height() -> f32 {
    0.3
}

fn trigger_size() -> [f32; 2] {
    [1.0, 1.0]
}

fn lamp_range() -> f32 {
    8.0
}

fn dock_power() -> f32 {
    150.0
}

fn dock_size() -> [f32; 2] {
    [0.8, 0.8]
}

/// The kinds of things, as scene files, programs and the editor name them.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ThingKind {
    Door,
    Drawer,
    Valve,
    Gauge,
    Button,
    Conveyor,
    Lift,
    Stairs,
    Ramp,
    Trigger,
    Dock,
    Light,
}

impl ThingKind {
    pub const ALL: [ThingKind; 12] = [
        ThingKind::Door,
        ThingKind::Drawer,
        ThingKind::Valve,
        ThingKind::Gauge,
        ThingKind::Button,
        ThingKind::Conveyor,
        ThingKind::Lift,
        ThingKind::Stairs,
        ThingKind::Ramp,
        ThingKind::Trigger,
        ThingKind::Dock,
        ThingKind::Light,
    ];

    /// As in scene files: "door", "stairs" and so on.
    pub fn name(self) -> &'static str {
        match self {
            ThingKind::Door => "door",
            ThingKind::Drawer => "drawer",
            ThingKind::Valve => "valve",
            ThingKind::Gauge => "gauge",
            ThingKind::Button => "button",
            ThingKind::Conveyor => "conveyor",
            ThingKind::Lift => "lift",
            ThingKind::Stairs => "stairs",
            ThingKind::Ramp => "ramp",
            ThingKind::Trigger => "trigger",
            ThingKind::Dock => "dock",
            ThingKind::Light => "light",
        }
    }

    pub fn parse(word: &str) -> Option<Self> {
        let word = word.trim();
        Self::ALL
            .into_iter()
            .find(|k| k.name().eq_ignore_ascii_case(word))
    }

    /// Whether its things have names, for programs to call them by.
    pub fn named(self) -> bool {
        !matches!(self, ThingKind::Stairs | ThingKind::Ramp | ThingKind::Light)
    }
}

/// How a thing is now, for programs: see `Simulation::thing_readings`.
#[derive(Clone, Debug, PartialEq)]
pub struct ThingReading<'a> {
    pub kind: ThingKind,
    pub name: &'a str,
    /// A door's or a valve's angle in rad, how far a drawer is out or how
    /// high a lift is in metres, a gauge's value, a conveyor's speed in m/s,
    /// how often a button was pressed, or the watts that a dock gives.
    pub value: f64,
    /// A door or drawer is open, a valve is turned open, a button is on, a
    /// conveyor runs, a lift moves, a robot is in a trigger zone, or a dock
    /// charges a robot.
    pub on: bool,
}

fn reading(kind: ThingKind, name: &str, value: f32, on: bool) -> ThingReading<'_> {
    ThingReading {
        kind,
        name,
        value: value.into(),
        on,
    }
}

/// Closer than this to where it is sent, a door, a drawer or a valve is
/// there: in rad or metres.
const ARRIVED: f32 = 0.01;
/// How high above the floor a door hangs, in metres.
const DOOR_GAP: f32 = 0.01;
/// How thick a door is, in metres.
const DOOR_THICK: f32 = 0.04;
/// How far below the floor a ramp's slope goes on, in metres.
const DIP: f32 = 0.03;
/// How fast doors, drawers and valves go at most when a program, a button
/// or a trigger zone moves them: rad/s or m/s.
const DRIVE: f32 = 0.8;
/// How hard the ends of their way stop them.
const STOP: f32 = 10.0;
/// How fast a belt gets what is on it to its own speed, in m/s².
const BELT_GRIP: f32 = 6.0;
/// A robot whose middle is higher than this above the floor is not on a
/// dock, in metres.
const DOCK_REACH: f32 = 1.0;

const WOOD: [f32; 3] = [0.62, 0.45, 0.30];
const STEEL: [f32; 3] = [0.70, 0.72, 0.75];
const VALVE_RED: [f32; 3] = [0.78, 0.16, 0.12];
const DARK: [f32; 3] = [0.15, 0.15, 0.17];
const FACE: [f32; 3] = [0.95, 0.95, 0.92];
const RED: [f32; 3] = [0.85, 0.12, 0.10];
const YELLOW: [f32; 3] = [0.88, 0.72, 0.18];
const CONCRETE: [f32; 3] = [0.58, 0.58, 0.56];
const PAD: [f32; 3] = [0.22, 0.48, 0.78];

/// What a button or a trigger zone does: by the numbers of the door, the
/// conveyor and the lift in the scene.
#[derive(Clone, Copy, Default)]
struct Deeds {
    opens: Option<usize>,
    starts: Option<usize>,
    lift: Option<usize>,
}

struct DoorSim {
    name: String,
    leaf: RigidBodyHandle,
    /// Its yaw while shut, and how far it opens, in rad.
    yaw: f32,
    swing: f32,
    latched: bool,
    /// Its latch holds it shut now.
    locked: bool,
    /// Where a program, a button or a trigger zone sends it: open or shut.
    want: Option<bool>,
    angle: f32,
}

struct DrawerSim {
    name: String,
    body: RigidBodyHandle,
    /// Where its front is while it is shut, and the way it pulls out.
    front: Vector,
    axis: Vector,
    travel: f32,
    want: Option<f32>,
    out: f32,
}

struct ValveSim {
    name: String,
    wheel: RigidBodyHandle,
    /// How it was turned at the start, and the way its axle points.
    rest: Rotation,
    axle: Vector,
    /// How far it turns, in rad.
    most: f32,
    want: Option<f32>,
    /// How far it is turned, in rad, counted over whole turns, and its last
    /// angle within a turn.
    angle: f32,
    last: f32,
}

struct GaugeSim {
    name: String,
    needle: RigidBodyHandle,
    face: Pose,
    range: [f32; 2],
    value: f32,
    /// The value that the needle shows now.
    shown: f32,
    follows: Option<usize>,
}

struct ButtonSim {
    name: String,
    cap: ColliderHandle,
    toggle: bool,
    deeds: Deeds,
    pressed: bool,
    on: bool,
    presses: u32,
}

struct ConveyorSim {
    name: String,
    belt: ColliderHandle,
    way: Vector,
    speed: f32,
    running: bool,
}

struct LiftSim {
    name: String,
    body: RigidBodyHandle,
    at: [f32; 2],
    stops: Vec<f32>,
    speed: f32,
    height: f32,
    target: f32,
}

struct TriggerSim {
    name: String,
    at: [f32; 2],
    half: [f32; 2],
    deeds: Deeds,
    inside: bool,
}

struct DockSim {
    name: String,
    at: [f32; 2],
    /// Its yaw, in rad.
    yaw: f32,
    half: [f32; 2],
    power: f32,
    /// What it gives now, in watts: see `Simulation::run_power`.
    giving: f32,
}

/// The scene's things in the physics, and how they are now.
pub(crate) struct Things {
    doors: Vec<DoorSim>,
    drawers: Vec<DrawerSim>,
    valves: Vec<ValveSim>,
    gauges: Vec<GaugeSim>,
    buttons: Vec<ButtonSim>,
    conveyors: Vec<ConveyorSim>,
    lifts: Vec<LiftSim>,
    triggers: Vec<TriggerSim>,
    docks: Vec<DockSim>,
    lights: Vec<SceneLight>,
    /// How bright cameras see the scene: 1 as by day indoors.
    brightness: f32,
    /// Whether anything above needs a step.
    any: bool,
    /// Where the robots are, and what touches a belt: kept to use again.
    spots: Vec<Vector>,
    touched: Vec<RigidBodyHandle>,
}

/// An angle in rad, turned into the range from -π to π.
fn wrap(a: f32) -> f32 {
    (a + PI).rem_euclid(TAU) - PI
}

fn at(x: f32, y: f32, z: f32) -> Pose {
    Pose::from_parts(Vector::new(x, y, z), Rotation::IDENTITY)
}

/// Where something is, turned by `yaw` degrees about z.
fn placed(x: f32, y: f32, z: f32, yaw: f32) -> Pose {
    let turn = Rotation::from_rotation_z(yaw.to_radians());
    Pose::from_parts(Vector::new(x, y, z), turn)
}

/// A thin disc, facing along x.
fn disc(radius: f32, thick: f32) -> SharedShape {
    let shape = SharedShape::cylinder(thick / 2.0, radius);
    let turn = Pose::from_rotation(Rotation::from_rotation_z(-FRAC_PI_2));
    SharedShape::compound(vec![(turn, shape)])
}

/// Adds a collider to `body`, in `color`.
fn attach(
    world: &mut PhysicsWorld,
    body: RigidBodyHandle,
    collider: ColliderBuilder,
    color: [f32; 3],
    colors: &mut Colors,
) -> ColliderHandle {
    let colliders = &mut world.colliders;
    let id = colliders.insert_with_parent(collider, body, &mut world.bodies);
    colors.push((id, color));
    id
}

/// The number of the thing called `name` in `all`.
fn find<T>(all: &[T], name: Option<&str>, of: impl Fn(&T) -> &str) -> Option<usize> {
    let name = name?.trim();
    all.iter()
        .position(|t| of(t).trim().eq_ignore_ascii_case(name))
}

impl Scene {
    /// Puts the scene's things into the physics. Their shapes go at the end
    /// of `colors`, and the names of those that cameras see into `names`.
    pub(crate) fn build_things(
        &self,
        world: &mut PhysicsWorld,
        colors: &mut Colors,
        names: &mut Names,
    ) -> Things {
        let mut things = Things {
            doors: Vec::new(),
            drawers: Vec::new(),
            valves: Vec::new(),
            gauges: Vec::new(),
            buttons: Vec::new(),
            conveyors: Vec::new(),
            lifts: Vec::new(),
            triggers: Vec::new(),
            docks: Vec::new(),
            lights: self.lights.clone(),
            brightness: brightness(&self.lights),
            any: false,
            spots: Vec::new(),
            touched: Vec::new(),
        };
        for d in &self.doors {
            things.doors.push(door(d, world, colors, names));
        }
        for d in &self.drawers {
            things.drawers.push(drawer(d, world, colors, names));
        }
        for v in &self.valves {
            things.valves.push(valve(v, world, colors, names));
        }
        for g in &self.gauges {
            let follows = find(&self.valves, g.follows.as_deref(), |v| v.name.as_str());
            things.gauges.push(gauge(g, follows, world, colors, names));
        }
        for b in &self.buttons {
            let deeds = self.deeds([&b.opens, &b.starts, &b.lift]);
            things.buttons.push(button(b, deeds, world, colors, names));
        }
        for c in &self.conveyors {
            things.conveyors.push(conveyor(c, world, colors, names));
        }
        for l in &self.lifts {
            things.lifts.push(lift(l, world, colors, names));
        }
        for s in &self.stairs {
            stairs(s, world, colors);
        }
        for r in &self.ramps {
            ramp(r, world, colors);
        }
        for t in &self.triggers {
            things.triggers.push(TriggerSim {
                name: t.name.clone(),
                at: t.at,
                half: t.size.map(|s| s / 2.0),
                deeds: self.deeds([&t.opens, &t.starts, &t.lift]),
                inside: false,
            });
        }
        for d in &self.docks {
            things.docks.push(dock(d, world, colors, names));
        }
        // Stairs, ramps and lights stand still.
        let acts = |k: &ThingKind| k.named() && self.count_of(*k) > 0;
        things.any = ThingKind::ALL.iter().any(acts);
        things
    }

    /// The door, conveyor and lift that a button or a trigger zone names.
    fn deeds(&self, [opens, starts, lift]: [&Option<String>; 3]) -> Deeds {
        Deeds {
            opens: find(&self.doors, opens.as_deref(), |d| d.name.as_str()),
            starts: find(&self.conveyors, starts.as_deref(), |c| c.name.as_str()),
            lift: find(&self.lifts, lift.as_deref(), |l| l.name.as_str()),
        }
    }
}

fn door(d: &Door, world: &mut PhysicsWorld, colors: &mut Colors, names: &mut Names) -> DoorSim {
    let [x, y] = d.at;
    let shut = placed(x, y, DOOR_GAP, d.yaw);
    let hinge = world.insert_body(RigidBodyBuilder::fixed().pose(shut));
    let open = if d.open { d.swing } else { 0.0 };
    let pose = placed(x, y, DOOR_GAP, d.yaw + open);
    let leaf = world.insert_body(RigidBodyBuilder::dynamic().pose(pose).angular_damping(3.0));
    let (w, h) = (d.width, d.height);
    let panel = ColliderBuilder::cuboid(w / 2.0, DOOR_THICK / 2.0, h / 2.0)
        .position(at(w / 2.0, 0.0, h / 2.0))
        .mass(20.0);
    let id = attach(world, leaf, panel, d.color.unwrap_or(WOOD), colors);
    names.insert(id, d.name.clone());
    // Through the door, so that it has a handle on each side.
    let handle_at = at(w - 0.1, 0.0, (1.0 - DOOR_GAP).min(h * 0.6));
    let handle = ColliderBuilder::cuboid(0.06, DOOR_THICK / 2.0 + 0.05, 0.015)
        .position(handle_at)
        .mass(0.2);
    attach(world, leaf, handle, STEEL, colors);
    let joint = RevoluteJointBuilder::new(Vector::Z).contacts_enabled(false);
    world.insert_impulse_joint(hinge, leaf, joint);
    let locked = d.latched && !d.open;
    if locked {
        world.bodies[leaf].lock_rotations(true, false);
    }
    DoorSim {
        name: d.name.clone(),
        leaf,
        yaw: d.yaw.to_radians(),
        swing: d.swing.to_radians(),
        latched: d.latched,
        locked,
        want: None,
        angle: open.to_radians(),
    }
}

fn drawer(
    d: &Drawer,
    world: &mut PhysicsWorld,
    colors: &mut Colors,
    names: &mut Names,
) -> DrawerSim {
    let [x, y, z] = d.at;
    let pose = placed(x, y, z, d.yaw);
    let [depth, width, height] = d.size.map(|s| s / 2.0);
    // The cabinet around it, which it does not touch: their joint keeps
    // them apart.
    let wall = 0.01;
    let cabinet = world.insert_body(RigidBodyBuilder::fixed().pose(pose));
    let (outer_w, outer_h) = (width + 2.0 * wall, height + 2.0 * wall);
    let sides = vec![
        (
            at(-depth, 0.0, height + wall),
            SharedShape::cuboid(depth, outer_w, wall),
        ),
        (
            at(-depth, 0.0, -height - wall),
            SharedShape::cuboid(depth, outer_w, wall),
        ),
        (
            at(-depth, width + wall, 0.0),
            SharedShape::cuboid(depth, wall, height),
        ),
        (
            at(-depth, -width - wall, 0.0),
            SharedShape::cuboid(depth, wall, height),
        ),
        (
            at(-2.0 * depth - wall, 0.0, 0.0),
            SharedShape::cuboid(wall, outer_w, outer_h),
        ),
    ];
    let shell = ColliderBuilder::new(SharedShape::compound(sides));
    attach(world, cabinet, shell, d.color.unwrap_or(STEEL), colors);
    // The drawer: a front, a bottom, sides and a back, open at the top.
    let slides = RigidBodyBuilder::dynamic().pose(pose).linear_damping(4.0);
    let body = world.insert_body(slides);
    let (deep, wide, high) = (depth - wall, width - wall, height - wall);
    let parts = vec![
        (
            at(-wall, 0.0, 0.0),
            SharedShape::cuboid(wall, width, height),
        ),
        (
            at(-depth, 0.0, -height + wall),
            SharedShape::cuboid(deep, wide, wall),
        ),
        (
            at(-depth, width - wall, 0.0),
            SharedShape::cuboid(deep, wall, high),
        ),
        (
            at(-depth, -width + wall, 0.0),
            SharedShape::cuboid(deep, wall, high),
        ),
        (
            at(-2.0 * depth + wall, 0.0, 0.0),
            SharedShape::cuboid(wall, wide, high),
        ),
    ];
    let tray = ColliderBuilder::new(SharedShape::compound(parts)).mass(3.0);
    let id = attach(world, body, tray, WOOD, colors);
    names.insert(id, d.name.clone());
    let handle = ColliderBuilder::cuboid(0.015, width.min(0.08), 0.012)
        .position(at(0.025, 0.0, 0.0))
        .mass(0.1);
    attach(world, body, handle, DARK, colors);
    let slide = PrismaticJointBuilder::new(Vector::X).contacts_enabled(false);
    world.insert_impulse_joint(cabinet, body, slide);
    DrawerSim {
        name: d.name.clone(),
        body,
        front: pose.translation,
        axis: pose.rotation * Vector::X,
        travel: d.travel,
        want: None,
        out: 0.0,
    }
}

fn valve(v: &Valve, world: &mut PhysicsWorld, colors: &mut Colors, names: &mut Names) -> ValveSim {
    let [x, y, z] = v.at;
    let pose = placed(x, y, z, v.yaw);
    let r = v.radius;
    let mount = world.insert_body(RigidBodyBuilder::fixed().pose(pose));
    // Its stem, back to the pipe or the wall.
    let stem = ColliderBuilder::new(disc(0.02, 0.12)).position(at(-0.07, 0.0, 0.0));
    attach(world, mount, stem, STEEL, colors);
    let turns = RigidBodyBuilder::dynamic().pose(pose).angular_damping(5.0);
    let wheel = world.insert_body(turns);
    let rim = ColliderBuilder::new(disc(r, 0.02)).mass(2.0);
    let id = attach(world, wheel, rim, v.color.unwrap_or(VALVE_RED), colors);
    names.insert(id, v.name.clone());
    // Spokes in front, which show how far it has turned.
    for (sy, sz) in [(0.9 * r, 0.012), (0.012, 0.9 * r)] {
        let spoke = ColliderBuilder::cuboid(0.01, sy, sz)
            .position(at(0.02, 0.0, 0.0))
            .mass(0.1);
        attach(world, wheel, spoke, DARK, colors);
    }
    let axle = RevoluteJointBuilder::new(Vector::X).contacts_enabled(false);
    world.insert_impulse_joint(mount, wheel, axle);
    ValveSim {
        name: v.name.clone(),
        wheel,
        rest: pose.rotation,
        axle: pose.rotation * Vector::X,
        most: v.turns * TAU,
        want: None,
        angle: 0.0,
        last: 0.0,
    }
}

/// The needle's turn about the dial's axis for a share of its range, from
/// 0 to 1: from down on the left, over the top, to down on the right.
fn needle_turn(share: f32) -> Rotation {
    let degrees = 135.0 - 270.0 * share.clamp(0.0, 1.0);
    Rotation::from_rotation_x(degrees.to_radians())
}

fn gauge(
    g: &Gauge,
    follows: Option<usize>,
    world: &mut PhysicsWorld,
    colors: &mut Colors,
    names: &mut Names,
) -> GaugeSim {
    let [x, y, z] = g.at;
    let face = placed(x, y, z, g.yaw);
    let r = g.radius;
    let case = world.insert_body(RigidBodyBuilder::fixed().pose(face));
    let back = ColliderBuilder::new(disc(r + 0.01, 0.03)).position(at(-0.02, 0.0, 0.0));
    attach(world, case, back, DARK, colors);
    let dial = ColliderBuilder::new(disc(r, 0.01));
    let id = attach(world, case, dial, FACE, colors);
    names.insert(id, g.name.clone());
    let share = (g.value - g.min) / (g.max - g.min);
    let turned = Pose::from_parts(face.translation, face.rotation * needle_turn(share));
    let moved = RigidBodyBuilder::kinematic_position_based().pose(turned);
    let needle = world.insert_body(moved);
    let pointer = ColliderBuilder::cuboid(0.004, 0.006, 0.4 * r).position(at(0.01, 0.0, 0.35 * r));
    attach(world, needle, pointer, RED, colors);
    GaugeSim {
        name: g.name.clone(),
        needle,
        face,
        range: [g.min, g.max],
        value: g.value,
        shown: g.value,
        follows,
    }
}

fn button(
    b: &Button,
    deeds: Deeds,
    world: &mut PhysicsWorld,
    colors: &mut Colors,
    names: &mut Names,
) -> ButtonSim {
    let [x, y, z] = b.at;
    let body = world.insert_body(RigidBodyBuilder::fixed().pose(placed(x, y, z, b.yaw)));
    let plate = ColliderBuilder::cuboid(0.01, 0.06, 0.06).position(at(-0.01, 0.0, 0.0));
    attach(world, body, plate, DARK, colors);
    let cap = ColliderBuilder::cuboid(0.015, 0.03, 0.03).position(at(0.015, 0.0, 0.0));
    let cap = attach(world, body, cap, b.color.unwrap_or(RED), colors);
    names.insert(cap, b.name.clone());
    ButtonSim {
        name: b.name.clone(),
        cap,
        toggle: b.toggle,
        deeds,
        pressed: false,
        on: false,
        presses: 0,
    }
}

fn conveyor(
    c: &Conveyor,
    world: &mut PhysicsWorld,
    colors: &mut Colors,
    names: &mut Names,
) -> ConveyorSim {
    let [x, y] = c.at;
    let [l, w, h] = c.size.map(|s| s / 2.0);
    let body = world.insert_body(RigidBodyBuilder::fixed().pose(placed(x, y, h, c.yaw)));
    // Without friction of its own: the belt moves what is on it.
    let top = ColliderBuilder::cuboid(l, w, h)
        .friction(0.0)
        .friction_combine_rule(CoefficientCombineRule::Min);
    let belt = attach(world, body, top, DARK, colors);
    names.insert(belt, c.name.clone());
    let yaw = c.yaw.to_radians();
    ConveyorSim {
        name: c.name.clone(),
        belt,
        way: Vector::new(yaw.cos(), yaw.sin(), 0.0),
        speed: c.speed,
        running: c.running,
    }
}

fn lift(l: &Lift, world: &mut PhysicsWorld, colors: &mut Colors, names: &mut Names) -> LiftSim {
    let [x, y] = l.at;
    let height = l.stops.first().copied().unwrap_or_default();
    let moved = RigidBodyBuilder::kinematic_position_based().pose(placed(x, y, height, l.yaw));
    let body = world.insert_body(moved);
    // A thin platform whose edges slope, so that what drives or walks gets
    // on it: its top is 3 mm above the floor where it stops.
    let [hl, hw] = l.size.map(|s| s / 2.0);
    let (top, bottom, edge) = (0.003, -0.02, 0.06);
    let (inner_l, inner_w) = ((hl - edge).max(0.01), (hw - edge).max(0.01));
    let mut corners = Vec::with_capacity(8);
    for (sx, sy) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
        corners.push(Vector::new(sx * hl, sy * hw, bottom));
        corners.push(Vector::new(sx * inner_l, sy * inner_w, top));
    }
    let flat = || SharedShape::cuboid(hl, hw, (top - bottom) / 2.0);
    let shape = SharedShape::convex_hull(&corners).unwrap_or_else(flat);
    let platform = ColliderBuilder::new(shape).friction(0.8);
    let id = attach(world, body, platform, YELLOW, colors);
    names.insert(id, l.name.clone());
    LiftSim {
        name: l.name.clone(),
        body,
        at: l.at,
        stops: l.stops.clone(),
        speed: l.speed,
        height,
        target: height,
    }
}

/// A dock: a thin pad whose edges slope, as a lift's platform, and its
/// charger, a post at the pad's far end, which cameras see by its name.
fn dock(d: &Dock, world: &mut PhysicsWorld, colors: &mut Colors, names: &mut Names) -> DockSim {
    let [x, y] = d.at;
    let body = world.insert_body(RigidBodyBuilder::fixed().pose(placed(x, y, 0.0, d.yaw)));
    let [hl, hw] = d.size.map(|s| s / 2.0);
    let (top, bottom, edge) = (0.003, -0.02, 0.04);
    let (inner_l, inner_w) = ((hl - edge).max(0.01), (hw - edge).max(0.01));
    let mut corners = Vec::with_capacity(8);
    for (sx, sy) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
        corners.push(Vector::new(sx * hl, sy * hw, bottom));
        corners.push(Vector::new(sx * inner_l, sy * inner_w, top));
    }
    let flat = || SharedShape::cuboid(hl, hw, (top - bottom) / 2.0);
    let shape = SharedShape::convex_hull(&corners).unwrap_or_else(flat);
    let pad = ColliderBuilder::new(shape).friction(0.8);
    attach(world, body, pad, PAD, colors);
    let (deep, wide, high) = (0.08, (0.6 * hw).max(0.05), 0.35);
    let post = ColliderBuilder::cuboid(deep / 2.0, wide, high / 2.0).position(at(
        hl + deep / 2.0,
        0.0,
        high / 2.0,
    ));
    let id = attach(world, body, post, DARK, colors);
    names.insert(id, d.name.clone());
    DockSim {
        name: d.name.clone(),
        at: d.at,
        yaw: d.yaw.to_radians(),
        half: [hl, hw],
        power: d.power,
        giving: 0.0,
    }
}

fn stairs(s: &Stairs, world: &mut PhysicsWorld, colors: &mut Colors) {
    let [x, y] = s.at;
    let body = world.insert_body(RigidBodyBuilder::fixed().pose(placed(x, y, 0.0, s.yaw)));
    let steps = (1..=s.steps.max(1)).map(|k| {
        let top = k as f32 * s.rise;
        let middle = at(s.run * (k as f32 - 0.5), 0.0, top / 2.0);
        (
            middle,
            SharedShape::cuboid(s.run / 2.0, s.width / 2.0, top / 2.0),
        )
    });
    let shape = SharedShape::compound(steps.collect());
    let collider = ColliderBuilder::new(shape).friction(0.8);
    attach(world, body, collider, s.color.unwrap_or(CONCRETE), colors);
}

fn ramp(r: &Ramp, world: &mut PhysicsWorld, colors: &mut Colors) {
    let [x, y] = r.at;
    let body = world.insert_body(RigidBodyBuilder::fixed().pose(placed(x, y, 0.0, r.yaw)));
    let half = r.width / 2.0;
    // Its slope goes on a little below the floor, so that a robot reaching
    // its foot meets the slope and goes up it, not a sharp edge that stops it.
    let below = (DIP * r.length / r.height.max(f32::EPSILON)).min(r.length);
    let dip = below * r.height / r.length.max(f32::EPSILON);
    let corners = [
        Vector::new(-below, half, -dip),
        Vector::new(-below, -half, -dip),
        Vector::new(r.length, half, 0.0),
        Vector::new(r.length, -half, 0.0),
        Vector::new(r.length, half, r.height),
        Vector::new(r.length, -half, r.height),
    ];
    let Some(shape) = SharedShape::convex_hull(&corners) else {
        return;
    };
    let collider = ColliderBuilder::new(shape).friction(0.8);
    attach(world, body, collider, r.color.unwrap_or(CONCRETE), colors);
}

/// How light it is by day at this time, from 0.15 at night to 1 at noon.
pub fn daylight(hours: f32) -> f32 {
    let up = (PI * (hours - 6.0) / 12.0).sin().max(0.0);
    0.15 + 0.85 * up.sqrt()
}

/// The way to the sun at this time of day, in the scene: x, y and z, z up.
/// It rises along x, is high in the sky at noon, and sets along -x. At
/// night, the moon is high in the sky.
pub fn sun_direction(hours: f32) -> [f32; 3] {
    let a = PI * (hours - 6.0) / 12.0;
    let way = match a.sin() > 0.0 {
        true => Vector::new(a.cos(), -0.35, a.sin()),
        false => Vector::new(0.3, -0.35, 1.0),
    };
    way.normalize().to_array()
}

/// How bright cameras see a scene with these lights: 1 as by day indoors.
fn brightness(lights: &[SceneLight]) -> f32 {
    let sun = lights.iter().find_map(|l| l.sun);
    let lamps = lights.iter().filter(|l| l.at.is_some());
    let lamps: f32 = lamps.map(|l| 0.25 * l.power).sum();
    match sun {
        Some(hours) => (daylight(hours) + lamps).min(1.0),
        None => 1.0,
    }
}

impl DoorSim {
    fn step(&mut self, world: &mut PhysicsWorld) {
        let leaf = &mut world.bodies[self.leaf];
        let along = *leaf.rotation() * Vector::X;
        self.angle = wrap(along.y.atan2(along.x) - self.yaw);
        let (low, high) = (self.swing.min(0.0), self.swing.max(0.0));
        if self.locked {
            return;
        }
        let mut spin = None;
        if let Some(open) = self.want {
            let to = if open { self.swing } else { 0.0 };
            if (to - self.angle).abs() >= ARRIVED {
                spin = Some(((to - self.angle) * 2.0).clamp(-DRIVE, DRIVE));
            } else {
                self.want = None;
            }
        }
        // Shut, its latch holds it, however it was shut.
        if self.latched && self.want.is_none() && self.angle.abs() < ARRIVED {
            self.locked = true;
            leaf.set_angvel(Vector::ZERO, false);
            leaf.lock_rotations(true, false);
            return;
        }
        // The ends of its way stop it.
        if self.angle > high {
            spin = Some(((high - self.angle) * STOP).min(0.0));
        } else if self.angle < low {
            spin = Some(((low - self.angle) * STOP).max(0.0));
        }
        if let Some(w) = spin {
            leaf.set_angvel(Vector::Z * w, true);
        }
    }

    /// Opens it, or shuts it.
    fn go(&mut self, open: bool, world: &mut PhysicsWorld) {
        if self.locked && !open {
            return;
        }
        self.want = Some(open);
        if self.locked {
            self.locked = false;
            world.bodies[self.leaf].lock_rotations(false, true);
        }
    }
}

impl DrawerSim {
    fn step(&mut self, world: &mut PhysicsWorld) {
        let body = &mut world.bodies[self.body];
        self.out = (body.translation() - self.front).dot(self.axis);
        let mut speed = None;
        if let Some(to) = self.want {
            if (to - self.out).abs() >= ARRIVED {
                speed = Some(((to - self.out) * 3.0).clamp(-DRIVE, DRIVE) / 2.0);
            } else {
                self.want = None;
            }
        }
        if self.out > self.travel {
            speed = Some(((self.travel - self.out) * STOP).min(0.0));
        } else if self.out < 0.0 {
            speed = Some((-self.out * STOP).max(0.0));
        }
        if let Some(v) = speed {
            body.set_linvel(self.axis * v, true);
        }
    }
}

impl ValveSim {
    fn step(&mut self, world: &mut PhysicsWorld) {
        let wheel = &mut world.bodies[self.wheel];
        let up = self.rest.inverse() * (*wheel.rotation() * Vector::Y);
        let now = up.z.atan2(up.y);
        self.angle += wrap(now - self.last);
        self.last = now;
        let mut spin = None;
        if let Some(to) = self.want {
            if (to - self.angle).abs() >= ARRIVED {
                spin = Some(((to - self.angle) * 3.0).clamp(-2.0, 2.0));
            } else {
                self.want = None;
            }
        }
        if self.angle > self.most {
            spin = Some(((self.most - self.angle) * STOP).min(0.0));
        } else if self.angle < 0.0 {
            spin = Some((-self.angle * STOP).max(0.0));
        }
        if let Some(w) = spin {
            wheel.set_angvel(self.axle * w, true);
        }
    }

    /// How far it is open, from 0 to 1.
    fn share(&self) -> f32 {
        (self.angle / self.most).clamp(0.0, 1.0)
    }
}

impl TriggerSim {
    fn covers(&self, p: &Vector) -> bool {
        (p.x - self.at[0]).abs() <= self.half[0] && (p.y - self.at[1]).abs() <= self.half[1]
    }
}

impl DockSim {
    fn covers(&self, p: &Vector) -> bool {
        let (sin, cos) = self.yaw.sin_cos();
        let (dx, dy) = (p.x - self.at[0], p.y - self.at[1]);
        let along = dx * cos + dy * sin;
        let across = dy * cos - dx * sin;
        along.abs() <= self.half[0] && across.abs() <= self.half[1]
    }
}

impl LiftSim {
    fn step(&mut self, world: &mut PhysicsWorld, dt: f32) {
        if self.height == self.target {
            return;
        }
        let most = self.speed * dt;
        self.height = match (self.target - self.height).abs() <= most {
            true => self.target,
            false => self.height + (self.target - self.height).signum() * most,
        };
        let [x, y] = self.at;
        let to = Vector::new(x, y, self.height);
        world.bodies[self.body].set_next_kinematic_translation(to);
    }

    /// Goes to its next stop, unless it is on its way.
    fn call(&mut self) {
        if self.height != self.target || self.stops.is_empty() {
            return;
        }
        let distance = |k: &usize| (self.stops[*k] - self.height).abs();
        let here = (0..self.stops.len()).min_by(|a, b| distance(a).total_cmp(&distance(b)));
        let next = (here.unwrap_or_default() + 1) % self.stops.len();
        self.target = self.stops[next];
    }

    /// Goes to this height, within its lowest and its highest stop.
    fn go(&mut self, height: f32) {
        let low = self.stops.iter().fold(f32::INFINITY, |a, &b| a.min(b));
        let high = self.stops.iter().fold(f32::NEG_INFINITY, |a, &b| a.max(b));
        if low <= high {
            self.target = height.clamp(low, high);
        }
    }
}

impl Things {
    /// Whether the scene has things that move or act.
    pub(crate) fn any(&self) -> bool {
        self.any
    }

    /// Whether something moves by itself now: a lift, or a door, drawer or
    /// valve that was sent somewhere.
    pub(crate) fn lively(&self) -> bool {
        let lifts = self.lifts.iter().any(|l| l.height != l.target);
        let doors = self.doors.iter().any(|d| d.want.is_some());
        let drawers = self.drawers.iter().any(|d| d.want.is_some());
        let valves = self.valves.iter().any(|v| v.want.is_some());
        lifts || doors || drawers || valves
    }

    pub(crate) fn brightness(&self) -> f32 {
        self.brightness
    }

    /// Whether the scene has charging docks.
    pub(crate) fn has_docks(&self) -> bool {
        !self.docks.is_empty()
    }

    /// Forgets what the docks gave: before the robots charge anew.
    pub(crate) fn docks_idle(&mut self) {
        for d in &mut self.docks {
            d.giving = 0.0;
        }
    }

    /// The dock whose pad is under `p`, a robot's middle, by its number, and
    /// its power in watts. Robots higher than `DOCK_REACH` above the floor,
    /// such as drones that fly over, are not on it.
    pub(crate) fn dock_under(&self, p: Vector) -> Option<(usize, f32)> {
        if p.z > DOCK_REACH {
            return None;
        }
        let k = self.docks.iter().position(|d| d.covers(&p))?;
        Some((k, self.docks[k].power))
    }

    /// The `k`th dock gives `watts` now, and its name.
    pub(crate) fn dock_gives(&mut self, k: usize, watts: f32) -> Option<&str> {
        let d = self.docks.get_mut(k)?;
        d.giving += watts;
        Some(&d.name)
    }

    /// Before a physics step: the robots' bodies are `robots`.
    pub(crate) fn step(
        &mut self,
        world: &mut PhysicsWorld,
        dt: f32,
        robots: impl Iterator<Item = RigidBodyHandle>,
    ) {
        if !self.triggers.is_empty() {
            self.spots.clear();
            self.spots
                .extend(robots.map(|h| world.bodies[h].translation()));
            for k in 0..self.triggers.len() {
                let t = &mut self.triggers[k];
                let inside = self.spots.iter().any(|p| t.covers(p));
                let entered = inside && !t.inside;
                t.inside = inside;
                let deeds = t.deeds;
                if entered {
                    self.apply(deeds, true, world);
                }
            }
        }
        for k in 0..self.buttons.len() {
            let b = &mut self.buttons[k];
            let touched = world
                .contact_pairs_with(b.cap)
                .any(|p| p.has_any_active_contact());
            let pressed = touched && !b.pressed;
            b.pressed = touched;
            if !b.toggle {
                b.on = touched;
            }
            if pressed {
                self.press(k, world);
            }
        }
        for d in &mut self.doors {
            d.step(world);
        }
        for d in &mut self.drawers {
            d.step(world);
        }
        for v in &mut self.valves {
            v.step(world);
        }
        let valves = &self.valves;
        for g in &mut self.gauges {
            if let Some(v) = g.follows.and_then(|k| valves.get(k)) {
                g.value = g.range[0] + (g.range[1] - g.range[0]) * v.share();
            }
            let span = g.range[1] - g.range[0];
            if (g.value - g.shown).abs() > 1e-4 * span.abs() {
                g.shown = g.value;
                let turn = needle_turn((g.value - g.range[0]) / span);
                let to = Pose::from_parts(g.face.translation, g.face.rotation * turn);
                world.bodies[g.needle].set_next_kinematic_position(to);
            }
        }
        for l in &mut self.lifts {
            l.step(world, dt);
        }
        for c in &self.conveyors {
            if !c.running || c.speed == 0.0 {
                continue;
            }
            self.touched.clear();
            for pair in world.contact_pairs_with(c.belt) {
                if !pair.has_any_active_contact() {
                    continue;
                }
                let other = match pair.collider1 == c.belt {
                    true => pair.collider2,
                    false => pair.collider1,
                };
                if let Some(body) = world.colliders.get(other).and_then(|o| o.parent()) {
                    self.touched.push(body);
                }
            }
            let want = c.way * c.speed;
            for &h in &self.touched {
                let body = &mut world.bodies[h];
                if !body.is_dynamic() {
                    continue;
                }
                let v = body.linvel();
                let flat = Vector::new(v.x, v.y, 0.0);
                let change = (want - flat).clamp_length_max(BELT_GRIP * dt);
                body.set_linvel(v + change, true);
            }
        }
    }

    /// The `k`th button is pressed.
    fn press(&mut self, k: usize, world: &mut PhysicsWorld) {
        let b = &mut self.buttons[k];
        b.presses += 1;
        let on = if b.toggle { !b.on } else { true };
        b.on = on;
        let deeds = b.deeds;
        self.apply(deeds, on, world);
    }

    /// Does what a button or a trigger zone does: `on`, or what a switch
    /// turned off does.
    fn apply(&mut self, deeds: Deeds, on: bool, world: &mut PhysicsWorld) {
        if let Some(d) = deeds.opens.and_then(|k| self.doors.get_mut(k)) {
            d.go(on, world);
        }
        if let Some(c) = deeds.starts.and_then(|k| self.conveyors.get_mut(k)) {
            c.running = on;
        }
        if let Some(l) = deeds.lift.and_then(|k| self.lifts.get_mut(k))
            && on
        {
            l.call();
        }
    }
}

fn plural(kind: ThingKind) -> String {
    match kind {
        ThingKind::Stairs => "stairs".into(),
        kind => format!("{}s", kind.name()),
    }
}

impl Simulation {
    /// How each of the scene's doors, drawers, valves, gauges, buttons,
    /// conveyors, lifts, trigger zones and docks is now. Empty without them.
    pub fn thing_readings(&self) -> Vec<ThingReading<'_>> {
        let t = &self.things;
        let mut out = Vec::new();
        if !t.any {
            return out;
        }
        for d in &t.doors {
            let open = d.angle.abs() > 0.05;
            out.push(reading(ThingKind::Door, &d.name, d.angle, open));
        }
        for d in &t.drawers {
            out.push(reading(ThingKind::Drawer, &d.name, d.out, d.out > 0.02));
        }
        for v in &t.valves {
            out.push(reading(ThingKind::Valve, &v.name, v.angle, v.angle > 0.05));
        }
        for g in &t.gauges {
            out.push(reading(ThingKind::Gauge, &g.name, g.value, false));
        }
        for b in &t.buttons {
            let presses = b.presses as f32;
            out.push(reading(ThingKind::Button, &b.name, presses, b.on));
        }
        for c in &t.conveyors {
            out.push(reading(ThingKind::Conveyor, &c.name, c.speed, c.running));
        }
        for l in &t.lifts {
            let moving = l.height != l.target;
            out.push(reading(ThingKind::Lift, &l.name, l.height, moving));
        }
        for z in &t.triggers {
            out.push(reading(ThingKind::Trigger, &z.name, 0.0, z.inside));
        }
        for d in &t.docks {
            out.push(reading(ThingKind::Dock, &d.name, d.giving, d.giving > 0.0));
        }
        out
    }

    /// How the thing of this kind called `name` is now.
    pub fn thing_reading(&self, kind: ThingKind, name: &str) -> anyhow::Result<ThingReading<'_>> {
        let name = name.trim();
        let all = self.thing_readings();
        let mut of_kind = all.iter().filter(|r| r.kind == kind);
        if let Some(found) = of_kind.find(|r| r.name.trim().eq_ignore_ascii_case(name)) {
            return Ok(found.clone());
        }
        let names: Vec<String> = (all.iter())
            .filter(|r| r.kind == kind)
            .map(|r| format!("'{}'", r.name))
            .collect();
        let (kind, kinds) = (kind.name(), plural(kind));
        if names.is_empty() {
            bail!("there is no {kind} called '{name}': the scene has no {kinds}");
        }
        bail!(
            "there is no {kind} called '{name}': its {kinds} are {}",
            names.join(", ")
        )
    }

    /// Does something with a thing of the scene, as a program asks:
    /// - a door or a drawer: "open" or "close";
    /// - a valve: "open", "close", or "turn" to `value` rad;
    /// - a gauge: "set" to show `value`;
    /// - a button: "press";
    /// - a conveyor: "start", "stop", or "speed" to run at `value` m/s;
    /// - a lift: "call" to its next stop, or "go" to the height `value`.
    ///
    /// An empty `act` does nothing, but checks the name.
    pub fn use_thing(
        &mut self,
        kind: ThingKind,
        name: &str,
        act: &str,
        value: Option<f64>,
    ) -> anyhow::Result<()> {
        self.thing_reading(kind, name)?;
        let act = act.trim().to_lowercase();
        if act.is_empty() {
            return Ok(());
        }
        let number = || -> anyhow::Result<f32> {
            let v = value.with_context(|| format!("'{act}' needs a value"))?;
            ensure!(v.is_finite(), "the value must be a number, not {v}");
            Ok(v as f32)
        };
        let same = |n: &str| n.trim().eq_ignore_ascii_case(name.trim());
        let (t, world) = (&mut self.things, &mut self.world);
        match kind {
            ThingKind::Door => {
                let Some(d) = t.doors.iter_mut().find(|d| same(&d.name)) else {
                    return Ok(());
                };
                match act.as_str() {
                    "open" => d.go(true, world),
                    "close" | "shut" => d.go(false, world),
                    _ => bail!("a door can open or close, not '{act}'"),
                }
            }
            ThingKind::Drawer => {
                let Some(d) = t.drawers.iter_mut().find(|d| same(&d.name)) else {
                    return Ok(());
                };
                d.want = Some(match act.as_str() {
                    "open" => d.travel,
                    "close" | "shut" => 0.0,
                    _ => bail!("a drawer can open or close, not '{act}'"),
                });
                world.bodies[d.body].wake_up(true);
            }
            ThingKind::Valve => {
                let Some(v) = t.valves.iter_mut().find(|v| same(&v.name)) else {
                    return Ok(());
                };
                v.want = Some(match act.as_str() {
                    "open" => v.most,
                    "close" | "shut" => 0.0,
                    "turn" => number()?.clamp(0.0, v.most),
                    _ => bail!("a valve can open, close or turn, not '{act}'"),
                });
                world.bodies[v.wheel].wake_up(true);
            }
            ThingKind::Gauge => {
                let Some(g) = t.gauges.iter_mut().find(|g| same(&g.name)) else {
                    return Ok(());
                };
                ensure!(act == "set", "a gauge can be set, not '{act}'");
                ensure!(
                    g.follows.is_none(),
                    "gauge '{}' shows a valve, so a program cannot set it",
                    g.name
                );
                g.value = number()?;
            }
            ThingKind::Button => {
                ensure!(act == "press", "a button can be pressed, not '{act}'");
                let k = t.buttons.iter().position(|b| same(&b.name));
                if let Some(k) = k {
                    t.press(k, world);
                }
            }
            ThingKind::Conveyor => {
                let Some(c) = t.conveyors.iter_mut().find(|c| same(&c.name)) else {
                    return Ok(());
                };
                match act.as_str() {
                    "start" => c.running = true,
                    "stop" => c.running = false,
                    "speed" => {
                        c.speed = number()?.clamp(-5.0, 5.0);
                        c.running = c.speed != 0.0;
                    }
                    _ => bail!("a conveyor can start, stop or take a speed, not '{act}'"),
                }
            }
            ThingKind::Lift => {
                let Some(l) = t.lifts.iter_mut().find(|l| same(&l.name)) else {
                    return Ok(());
                };
                match act.as_str() {
                    "call" => l.call(),
                    "go" => l.go(number()?),
                    _ => bail!("a lift can be called or go to a height, not '{act}'"),
                }
            }
            ThingKind::Stairs
            | ThingKind::Ramp
            | ThingKind::Trigger
            | ThingKind::Dock
            | ThingKind::Light => {
                bail!("a {} does nothing that a program asks", kind.name())
            }
        }
        Ok(())
    }

    /// Whether `words` hold for a thing of the scene, as a test suite
    /// checks: the kind, its name, and how it is, such as "door main open",
    /// "valve v1 at 90" (degrees), "lift platform at 1.2" (metres),
    /// "gauge p1 at 5", "button call pressed", "conveyor belt running" or
    /// "dock base charging"; or for the first robot's battery, "battery
    /// above 20" or "battery below 50" (percent), "battery charging" or
    /// "battery empty".
    /// Fails when the words make no sense, or the thing is not there.
    pub fn thing_holds(&self, words: &str) -> anyhow::Result<bool> {
        let words = words.trim();
        if let Some(how) = words.strip_prefix("battery ") {
            return self.battery_holds(how.trim());
        }
        let wrong = || format!("'{words}' should be a kind, a name and how it is");
        let (kind, rest) = words.split_once(' ').with_context(wrong)?;
        let unknown = || format!("'{kind}' is not a kind of thing in a scene");
        let kind = ThingKind::parse(kind).with_context(unknown)?;
        let rest = rest.trim();
        if let Some((name, number)) = rest.rsplit_once(" at ") {
            let digits = number.trim().trim_end_matches(['°', 'm']).trim();
            let not_number = || format!("'{number}' is not a number");
            let want = digits.parse::<f64>().with_context(not_number)?;
            let r = self.thing_reading(kind, name)?;
            let (value, close) = match kind {
                ThingKind::Door | ThingKind::Valve => (r.value.to_degrees(), 5.0),
                ThingKind::Gauge => (r.value, 0.02 * self.gauge_span(r.name)),
                ThingKind::Drawer | ThingKind::Lift => (r.value, 0.03),
                _ => (r.value, 0.01),
            };
            return Ok((value - want).abs() <= close);
        }
        let (name, how) = rest.rsplit_once(' ').with_context(wrong)?;
        let on = match how.to_lowercase().as_str() {
            "open" | "pressed" | "on" | "running" | "moving" | "occupied" | "charging" => true,
            "closed" | "shut" | "released" | "off" | "stopped" | "still" | "empty" | "free" => {
                false
            }
            _ => bail!(
                "'{how}' should be open, closed, pressed, on, off, running, stopped or charging"
            ),
        };
        Ok(self.thing_reading(kind, name)?.on == on)
    }

    /// Whether `how` holds for the first robot's battery: "above 20" or
    /// "below 50" percent, "charging" or "empty".
    fn battery_holds(&self, how: &str) -> anyhow::Result<bool> {
        let b = self.battery_of(0);
        let b = b.context("the robot has no battery in its file")?;
        if let Some((side, number)) = how.split_once(' ') {
            let digits = number.trim().trim_end_matches('%').trim();
            let not_number = || format!("'{number}' is not a number");
            let want = digits.parse::<f64>().with_context(not_number)?;
            return match side {
                "above" => Ok(b.percent > want),
                "below" => Ok(b.percent < want),
                _ => bail!("'battery {how}' should be battery above or below a percent"),
            };
        }
        match how {
            "charging" => Ok(b.charging),
            "empty" => Ok(b.empty),
            _ => bail!("'battery {how}' should be above or below a percent, charging or empty"),
        }
    }

    /// How far a gauge's dial goes, from its least to its most.
    fn gauge_span(&self, name: &str) -> f64 {
        let g = self.things.gauges.iter().find(|g| g.name == name);
        g.map_or(1.0, |g| f64::from((g.range[1] - g.range[0]).abs()))
    }

    /// The scene's lights: the sun at a time of day, and lamps.
    pub fn scene_lights(&self) -> &[SceneLight] {
        &self.things.lights
    }

    /// The value that a gauge called `name` shows, as `camera` on the `i`th
    /// robot reads it: when it sees the gauge, rounded to a hundredth of
    /// its dial. None when it does not see it.
    pub fn read_gauge_of(&self, i: usize, camera: &Camera, name: &str) -> Option<f64> {
        let seen = self.seen_of(i, camera, name)?;
        let same = |g: &&GaugeSim| g.name.eq_ignore_ascii_case(&seen.name);
        let g = self.things.gauges.iter().find(same)?;
        let step = (g.range[1] - g.range[0]) / 100.0;
        let read = match step == 0.0 {
            true => g.value,
            false => (g.value / step).round() * step,
        };
        Some(read.into())
    }
}

impl Scene {
    /// Whether the numbers and names of the scene's things make sense, and
    /// what buttons, trigger zones and gauges name is there.
    pub(super) fn check_things(&self) -> anyhow::Result<()> {
        own_names(ThingKind::Door, &self.doors, |d| d.name.as_str())?;
        own_names(ThingKind::Drawer, &self.drawers, |d| d.name.as_str())?;
        own_names(ThingKind::Valve, &self.valves, |v| v.name.as_str())?;
        own_names(ThingKind::Gauge, &self.gauges, |g| g.name.as_str())?;
        own_names(ThingKind::Button, &self.buttons, |b| b.name.as_str())?;
        own_names(ThingKind::Conveyor, &self.conveyors, |c| c.name.as_str())?;
        own_names(ThingKind::Lift, &self.lifts, |l| l.name.as_str())?;
        own_names(ThingKind::Trigger, &self.triggers, |t| t.name.as_str())?;
        own_names(ThingKind::Dock, &self.docks, |d| d.name.as_str())?;
        for d in &self.doors {
            let what = format!("door '{}'", d.name);
            numbers(&what, "at", &d.at)?;
            numbers(&what, "yaw", &[d.yaw])?;
            sizes(&what, &[d.width, d.height])?;
            ensure!(
                d.swing.is_finite() && d.swing.abs() <= 170.0,
                "{what}: swing must be from -170 to 170 degrees, not {}",
                d.swing
            );
        }
        for d in &self.drawers {
            let what = format!("drawer '{}'", d.name);
            numbers(&what, "at", &d.at)?;
            numbers(&what, "yaw", &[d.yaw])?;
            sizes(&what, &d.size)?;
            ensure!(
                positive(d.travel) && d.travel <= d.size[0],
                "{what}: travel must be more than 0 and at most its depth, not {}",
                d.travel
            );
        }
        for v in &self.valves {
            let what = format!("valve '{}'", v.name);
            numbers(&what, "at", &v.at)?;
            numbers(&what, "yaw", &[v.yaw])?;
            sizes(&what, &[v.radius])?;
            ensure!(
                positive(v.turns) && v.turns <= 100.0,
                "{what}: turns must be more than 0 and at most 100, not {}",
                v.turns
            );
        }
        for g in &self.gauges {
            let what = format!("gauge '{}'", g.name);
            numbers(&what, "at", &g.at)?;
            numbers(&what, "yaw", &[g.yaw])?;
            sizes(&what, &[g.radius])?;
            numbers(&what, "value", &[g.min, g.max, g.value])?;
            ensure!(g.min != g.max, "{what}: min and max must differ");
            if let Some(valve) = &g.follows {
                let found = find(&self.valves, Some(valve.as_str()), |v| v.name.as_str());
                ensure!(
                    found.is_some(),
                    "{what}: there is no valve '{valve}' to follow"
                );
            }
        }
        for b in &self.buttons {
            let what = format!("button '{}'", b.name);
            numbers(&what, "at", &b.at)?;
            numbers(&what, "yaw", &[b.yaw])?;
            self.check_deeds(&what, [&b.opens, &b.starts, &b.lift])?;
        }
        for c in &self.conveyors {
            let what = format!("conveyor '{}'", c.name);
            numbers(&what, "at", &c.at)?;
            numbers(&what, "yaw", &[c.yaw])?;
            sizes(&what, &c.size)?;
            ensure!(
                c.speed.is_finite() && c.speed.abs() <= 5.0,
                "{what}: speed must be from -5 to 5 m/s, not {}",
                c.speed
            );
        }
        for l in &self.lifts {
            let what = format!("lift '{}'", l.name);
            numbers(&what, "at", &l.at)?;
            numbers(&what, "yaw", &[l.yaw])?;
            sizes(&what, &l.size)?;
            ensure!(!l.stops.is_empty(), "{what}: it needs at least one stop");
            let within = |s: &f32| s.is_finite() && (0.0..=50.0).contains(s);
            ensure!(
                l.stops.iter().all(within),
                "{what}: stops must be from 0 to 50 m, not {}",
                list(&l.stops)
            );
            ensure!(
                positive(l.speed) && l.speed <= 5.0,
                "{what}: speed must be more than 0 and at most 5 m/s, not {}",
                l.speed
            );
        }
        for (i, s) in self.stairs.iter().enumerate() {
            let what = format!("stairs {}", i + 1);
            numbers(&what, "at", &s.at)?;
            numbers(&what, "yaw", &[s.yaw])?;
            sizes(&what, &[s.rise, s.run, s.width])?;
            ensure!(
                (1..=100).contains(&s.steps),
                "{what}: steps must be from 1 to 100, not {}",
                s.steps
            );
        }
        for (i, r) in self.ramps.iter().enumerate() {
            let what = format!("ramp {}", i + 1);
            numbers(&what, "at", &r.at)?;
            numbers(&what, "yaw", &[r.yaw])?;
            sizes(&what, &[r.length, r.width, r.height])?;
        }
        for t in &self.triggers {
            let what = format!("trigger '{}'", t.name);
            numbers(&what, "at", &t.at)?;
            sizes(&what, &t.size)?;
            self.check_deeds(&what, [&t.opens, &t.starts, &t.lift])?;
        }
        for d in &self.docks {
            let what = format!("dock '{}'", d.name);
            numbers(&what, "at", &d.at)?;
            numbers(&what, "yaw", &[d.yaw])?;
            sizes(&what, &d.size)?;
            ensure!(
                d.power.is_finite() && d.power >= 0.0,
                "{what}: power must be 0 or more watts, not {}",
                d.power
            );
        }
        self.check_lights()
    }

    fn check_lights(&self) -> anyhow::Result<()> {
        for (i, l) in self.lights.iter().enumerate() {
            let what = format!("light {}", i + 1);
            match (l.sun, l.at) {
                (Some(hours), None) => ensure!(
                    (0.0..=24.0).contains(&hours),
                    "{what}: sun must be a time of day from 0 to 24 hours, not {hours}"
                ),
                (None, Some(at)) => numbers(&what, "at", &at)?,
                _ => bail!("{what}: it needs either sun, a time of day, or at, for a lamp"),
            }
            ensure!(
                l.power.is_finite() && l.power >= 0.0,
                "{what}: power must be 0 or more, not {}",
                l.power
            );
            sizes(&what, &[l.range])?;
            let colour = l.color.unwrap_or([1.0; 3]);
            ensure!(
                colour.iter().all(|c| (0.0..=1.0).contains(c)),
                "{what}: each of color's red, green and blue must be from 0 to 1"
            );
        }
        let suns = self.lights.iter().filter(|l| l.sun.is_some()).count();
        ensure!(suns <= 1, "a scene has one sun at the most");
        Ok(())
    }

    /// Whether the door, conveyor and lift that a button or a trigger zone
    /// names are there.
    fn check_deeds(&self, what: &str, names: [&Option<String>; 3]) -> anyhow::Result<()> {
        let found = self.deeds(names);
        let [opens, starts, lift] = names;
        if let Some(name) = opens.as_ref().filter(|_| found.opens.is_none()) {
            bail!("{what}: there is no door '{name}' to open");
        }
        if let Some(name) = starts.as_ref().filter(|_| found.starts.is_none()) {
            bail!("{what}: there is no conveyor '{name}' to start");
        }
        if let Some(name) = lift.as_ref().filter(|_| found.lift.is_none()) {
            bail!("{what}: there is no lift '{name}' to call");
        }
        Ok(())
    }
}

/// Every one of a kind needs a name of its own.
fn own_names<T>(kind: ThingKind, all: &[T], name: impl Fn(&T) -> &str) -> anyhow::Result<()> {
    let kind = kind.name();
    for (i, thing) in all.iter().enumerate() {
        let own = name(thing).trim();
        ensure!(!own.is_empty(), "{kind} {}: name must not be empty", i + 1);
        let same = |t: &T| name(t).trim().eq_ignore_ascii_case(own);
        ensure!(
            !all[..i].iter().any(same),
            "two of the {kind}s are called '{own}'"
        );
    }
    Ok(())
}

/// The sizes must be more than 0.
fn sizes(what: &str, all: &[f32]) -> anyhow::Result<()> {
    ensure!(
        all.iter().all(|&s| positive(s)),
        "{what}: sizes must be more than 0, not {}",
        list(all)
    );
    Ok(())
}

/// For the scene editor: the things of each kind, by their number.
impl Scene {
    /// How many things of a kind the scene has.
    pub fn count_of(&self, kind: ThingKind) -> usize {
        match kind {
            ThingKind::Door => self.doors.len(),
            ThingKind::Drawer => self.drawers.len(),
            ThingKind::Valve => self.valves.len(),
            ThingKind::Gauge => self.gauges.len(),
            ThingKind::Button => self.buttons.len(),
            ThingKind::Conveyor => self.conveyors.len(),
            ThingKind::Lift => self.lifts.len(),
            ThingKind::Stairs => self.stairs.len(),
            ThingKind::Ramp => self.ramps.len(),
            ThingKind::Trigger => self.triggers.len(),
            ThingKind::Dock => self.docks.len(),
            ThingKind::Light => self.lights.len(),
        }
    }

    /// The box around the `i`th thing of a kind: its middle, its size, and
    /// its yaw in rad. None if it is not there, or has no place, as the sun.
    pub fn thing_box(&self, kind: ThingKind, i: usize) -> Option<([f32; 3], [f32; 3], f32)> {
        Some(match kind {
            ThingKind::Door => {
                let d = self.doors.get(i)?;
                let [x, y] = ahead(d.at, d.yaw, d.width / 2.0);
                let size = [d.width, 0.1, d.height];
                ([x, y, d.height / 2.0], size, d.yaw.to_radians())
            }
            ThingKind::Drawer => {
                let d = self.drawers.get(i)?;
                let [x, y] = ahead([d.at[0], d.at[1]], d.yaw, -d.size[0] / 2.0);
                ([x, y, d.at[2]], d.size, d.yaw.to_radians())
            }
            ThingKind::Valve => {
                let v = self.valves.get(i)?;
                let d = 2.0 * v.radius;
                (v.at, [0.1, d, d], v.yaw.to_radians())
            }
            ThingKind::Gauge => {
                let g = self.gauges.get(i)?;
                let d = 2.0 * g.radius;
                (g.at, [0.06, d, d], g.yaw.to_radians())
            }
            ThingKind::Button => {
                let b = self.buttons.get(i)?;
                (b.at, [0.05, 0.12, 0.12], b.yaw.to_radians())
            }
            ThingKind::Conveyor => {
                let c = self.conveyors.get(i)?;
                let [x, y] = c.at;
                ([x, y, c.size[2] / 2.0], c.size, c.yaw.to_radians())
            }
            ThingKind::Lift => {
                let l = self.lifts.get(i)?;
                let [x, y] = l.at;
                let z = l.stops.first().copied().unwrap_or_default();
                let [length, width] = l.size;
                ([x, y, z], [length, width, 0.1], l.yaw.to_radians())
            }
            ThingKind::Stairs => {
                let s = self.stairs.get(i)?;
                let n = s.steps.max(1) as f32;
                let [x, y] = ahead(s.at, s.yaw, n * s.run / 2.0);
                let size = [n * s.run, s.width, n * s.rise];
                ([x, y, size[2] / 2.0], size, s.yaw.to_radians())
            }
            ThingKind::Ramp => {
                let r = self.ramps.get(i)?;
                let [x, y] = ahead(r.at, r.yaw, r.length / 2.0);
                let size = [r.length, r.width, r.height];
                ([x, y, r.height / 2.0], size, r.yaw.to_radians())
            }
            ThingKind::Trigger => {
                let t = self.triggers.get(i)?;
                ([t.at[0], t.at[1], 0.01], [t.size[0], t.size[1], 0.02], 0.0)
            }
            ThingKind::Dock => {
                let d = self.docks.get(i)?;
                let [length, width] = d.size;
                (
                    [d.at[0], d.at[1], 0.05],
                    [length, width, 0.1],
                    d.yaw.to_radians(),
                )
            }
            ThingKind::Light => (self.lights.get(i)?.at?, [0.3; 3], 0.0),
        })
    }

    /// Moves the `i`th thing of a kind so that the middle of its box is
    /// over `to`, x and y.
    pub fn move_thing(&mut self, kind: ThingKind, i: usize, to: [f32; 2]) {
        let Some((middle, ..)) = self.thing_box(kind, i) else {
            return;
        };
        let by = [to[0] - middle[0], to[1] - middle[1]];
        let flat = |at: &mut [f32; 2]| *at = [at[0] + by[0], at[1] + by[1]];
        let high = |at: &mut [f32; 3]| {
            at[0] += by[0];
            at[1] += by[1];
        };
        match kind {
            ThingKind::Door => flat(&mut self.doors[i].at),
            ThingKind::Drawer => high(&mut self.drawers[i].at),
            ThingKind::Valve => high(&mut self.valves[i].at),
            ThingKind::Gauge => high(&mut self.gauges[i].at),
            ThingKind::Button => high(&mut self.buttons[i].at),
            ThingKind::Conveyor => flat(&mut self.conveyors[i].at),
            ThingKind::Lift => flat(&mut self.lifts[i].at),
            ThingKind::Stairs => flat(&mut self.stairs[i].at),
            ThingKind::Ramp => flat(&mut self.ramps[i].at),
            ThingKind::Trigger => flat(&mut self.triggers[i].at),
            ThingKind::Dock => flat(&mut self.docks[i].at),
            ThingKind::Light => {
                if let Some(at) = &mut self.lights[i].at {
                    high(at);
                }
            }
        }
    }

    /// Turns the `i`th thing of a kind by `by` degrees about the middle of
    /// its box. Its angle stays from -180 to 180 degrees.
    pub fn turn_thing(&mut self, kind: ThingKind, i: usize, by: f32) {
        let Some((middle, ..)) = self.thing_box(kind, i) else {
            return;
        };
        let turn = |yaw: &mut f32| *yaw = (*yaw + by + 180.0).rem_euclid(360.0) - 180.0;
        match kind {
            ThingKind::Door => turn(&mut self.doors[i].yaw),
            ThingKind::Drawer => turn(&mut self.drawers[i].yaw),
            ThingKind::Valve => turn(&mut self.valves[i].yaw),
            ThingKind::Gauge => turn(&mut self.gauges[i].yaw),
            ThingKind::Button => turn(&mut self.buttons[i].yaw),
            ThingKind::Conveyor => turn(&mut self.conveyors[i].yaw),
            ThingKind::Lift => turn(&mut self.lifts[i].yaw),
            ThingKind::Stairs => turn(&mut self.stairs[i].yaw),
            ThingKind::Ramp => turn(&mut self.ramps[i].yaw),
            ThingKind::Dock => turn(&mut self.docks[i].yaw),
            ThingKind::Trigger | ThingKind::Light => {}
        }
        // It keeps its place.
        self.move_thing(kind, i, [middle[0], middle[1]]);
    }

    pub fn remove_thing(&mut self, kind: ThingKind, i: usize) {
        if i >= self.count_of(kind) {
            return;
        }
        match kind {
            ThingKind::Door => _ = self.doors.remove(i),
            ThingKind::Drawer => _ = self.drawers.remove(i),
            ThingKind::Valve => _ = self.valves.remove(i),
            ThingKind::Gauge => _ = self.gauges.remove(i),
            ThingKind::Button => _ = self.buttons.remove(i),
            ThingKind::Conveyor => _ = self.conveyors.remove(i),
            ThingKind::Lift => _ = self.lifts.remove(i),
            ThingKind::Stairs => _ = self.stairs.remove(i),
            ThingKind::Ramp => _ = self.ramps.remove(i),
            ThingKind::Trigger => _ = self.triggers.remove(i),
            ThingKind::Dock => _ = self.docks.remove(i),
            ThingKind::Light => _ = self.lights.remove(i),
        }
        self.forget_names();
    }

    /// Buttons, trigger zones and gauges stop naming things that are gone.
    fn forget_names(&mut self) {
        let doors: Vec<String> = self.doors.iter().map(|d| d.name.clone()).collect();
        let belts: Vec<String> = self.conveyors.iter().map(|c| c.name.clone()).collect();
        let lifts: Vec<String> = self.lifts.iter().map(|l| l.name.clone()).collect();
        let valves: Vec<String> = self.valves.iter().map(|v| v.name.clone()).collect();
        let keep = |name: &mut Option<String>, all: &[String]| {
            let gone = |n: &String| find(all, Some(n.as_str()), |a| a.as_str()).is_none();
            if name.as_ref().is_some_and(gone) {
                *name = None;
            }
        };
        for b in &mut self.buttons {
            keep(&mut b.opens, &doors);
            keep(&mut b.starts, &belts);
            keep(&mut b.lift, &lifts);
        }
        for t in &mut self.triggers {
            keep(&mut t.opens, &doors);
            keep(&mut t.starts, &belts);
            keep(&mut t.lift, &lifts);
        }
        for g in &mut self.gauges {
            keep(&mut g.follows, &valves);
        }
    }

    /// The names of the things of a kind.
    fn names_of(&self, kind: ThingKind) -> Vec<&str> {
        match kind {
            ThingKind::Door => self.doors.iter().map(|d| d.name.as_str()).collect(),
            ThingKind::Drawer => self.drawers.iter().map(|d| d.name.as_str()).collect(),
            ThingKind::Valve => self.valves.iter().map(|v| v.name.as_str()).collect(),
            ThingKind::Gauge => self.gauges.iter().map(|g| g.name.as_str()).collect(),
            ThingKind::Button => self.buttons.iter().map(|b| b.name.as_str()).collect(),
            ThingKind::Conveyor => self.conveyors.iter().map(|c| c.name.as_str()).collect(),
            ThingKind::Lift => self.lifts.iter().map(|l| l.name.as_str()).collect(),
            ThingKind::Trigger => self.triggers.iter().map(|t| t.name.as_str()).collect(),
            ThingKind::Dock => self.docks.iter().map(|d| d.name.as_str()).collect(),
            ThingKind::Stairs | ThingKind::Ramp | ThingKind::Light => Vec::new(),
        }
    }

    /// The names of the things of a kind, for the scene editor to choose
    /// from. None for stairs, ramps and lights, which have no names.
    pub fn thing_names(&self, kind: ThingKind) -> Vec<String> {
        let names = self.names_of(kind);
        names.into_iter().map(str::to_owned).collect()
    }

    /// A name that no other thing of the kind has: "Door 2".
    fn free_thing_name(&self, kind: ThingKind) -> String {
        let taken = self.names_of(kind);
        let word = kind.name();
        let title = word[..1].to_uppercase() + &word[1..];
        let free = |n: &String| !taken.iter().any(|t| t.trim().eq_ignore_ascii_case(n));
        (1..)
            .map(|n| format!("{title} {n}"))
            .find(free)
            .unwrap_or_default()
    }

    /// Adds a thing of a kind with the middle of its box at `at`, x and y,
    /// as it comes ready-made. Returns its number.
    pub fn add_thing(&mut self, kind: ThingKind, at: [f32; 2]) -> usize {
        let name = self.free_thing_name(kind);
        let [x, y] = at;
        match kind {
            ThingKind::Door => self.doors.push(Door {
                name,
                at,
                yaw: 0.0,
                width: door_width(),
                height: door_height(),
                swing: quarter(),
                latched: false,
                open: false,
                color: None,
            }),
            ThingKind::Drawer => self.drawers.push(Drawer {
                name,
                at: [x, y, 0.6],
                yaw: 0.0,
                size: drawer_size(),
                travel: drawer_travel(),
                color: None,
            }),
            ThingKind::Valve => self.valves.push(Valve {
                name,
                at: [x, y, 1.0],
                yaw: 0.0,
                radius: valve_radius(),
                turns: 1.0,
                color: None,
            }),
            ThingKind::Gauge => self.gauges.push(Gauge {
                name,
                at: [x, y, 1.4],
                yaw: 0.0,
                radius: gauge_radius(),
                min: 0.0,
                max: ten(),
                unit: String::new(),
                value: 0.0,
                follows: None,
            }),
            ThingKind::Button => self.buttons.push(Button {
                name,
                at: [x, y, 1.0],
                yaw: 0.0,
                toggle: false,
                opens: None,
                starts: None,
                lift: None,
                color: None,
            }),
            ThingKind::Conveyor => self.conveyors.push(Conveyor {
                name,
                at,
                yaw: 0.0,
                size: belt_size(),
                speed: belt_speed(),
                running: true,
            }),
            ThingKind::Lift => self.lifts.push(Lift {
                name,
                at,
                yaw: 0.0,
                size: lift_size(),
                stops: lift_stops(),
                speed: lift_speed(),
            }),
            ThingKind::Stairs => self.stairs.push(Stairs {
                at,
                yaw: 0.0,
                steps: five(),
                rise: rise(),
                run: run(),
                width: 1.0,
                color: None,
            }),
            ThingKind::Ramp => self.ramps.push(Ramp {
                at,
                yaw: 0.0,
                length: two(),
                width: 1.0,
                height: ramp_height(),
                color: None,
            }),
            ThingKind::Trigger => self.triggers.push(Trigger {
                name,
                at,
                size: trigger_size(),
                opens: None,
                starts: None,
                lift: None,
            }),
            ThingKind::Dock => self.docks.push(Dock {
                name,
                at,
                yaw: 0.0,
                power: dock_power(),
                size: dock_size(),
            }),
            ThingKind::Light => self.lights.push(SceneLight {
                sun: None,
                at: Some([x, y, 2.5]),
                color: None,
                power: 1.0,
                range: lamp_range(),
            }),
        }
        let i = self.count_of(kind) - 1;
        self.move_thing(kind, i, at);
        i
    }

    /// Adds a copy of the `i`th thing of a kind, with a name of its own.
    /// Returns its number. The sun is not copied.
    pub fn copy_thing(&mut self, kind: ThingKind, i: usize) -> Option<usize> {
        let name = self.free_thing_name(kind);
        match kind {
            ThingKind::Door => {
                let door = self.doors.get(i)?.clone();
                self.doors.push(Door { name, ..door });
            }
            ThingKind::Drawer => {
                let drawer = self.drawers.get(i)?.clone();
                self.drawers.push(Drawer { name, ..drawer });
            }
            ThingKind::Valve => {
                let valve = self.valves.get(i)?.clone();
                self.valves.push(Valve { name, ..valve });
            }
            ThingKind::Gauge => {
                let gauge = self.gauges.get(i)?.clone();
                self.gauges.push(Gauge { name, ..gauge });
            }
            ThingKind::Button => {
                let button = self.buttons.get(i)?.clone();
                self.buttons.push(Button { name, ..button });
            }
            ThingKind::Conveyor => {
                let belt = self.conveyors.get(i)?.clone();
                self.conveyors.push(Conveyor { name, ..belt });
            }
            ThingKind::Lift => {
                let lift = self.lifts.get(i)?.clone();
                self.lifts.push(Lift { name, ..lift });
            }
            ThingKind::Stairs => self.stairs.push(self.stairs.get(i)?.clone()),
            ThingKind::Ramp => self.ramps.push(self.ramps.get(i)?.clone()),
            ThingKind::Trigger => {
                let zone = self.triggers.get(i)?.clone();
                self.triggers.push(Trigger { name, ..zone });
            }
            ThingKind::Dock => {
                let dock = self.docks.get(i)?.clone();
                self.docks.push(Dock { name, ..dock });
            }
            ThingKind::Light => {
                let lamp = self.lights.get(i)?.clone();
                lamp.at?;
                self.lights.push(lamp);
            }
        }
        Some(self.count_of(kind) - 1)
    }
}

/// From a spot on the floor, `far` metres the way of `yaw` degrees.
fn ahead([x, y]: [f32; 2], yaw: f32, far: f32) -> [f32; 2] {
    let (sin, cos) = yaw.to_radians().sin_cos();
    [x + far * cos, y + far * sin]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn things_are_saved_and_loaded() {
        let text = "name = \"Plant\"\nfloor = [10.0, 10.0]\n\
                    [[door]]\nname = \"main\"\nat = [1.0, 0.0]\nlatched = true\n\
                    [[valve]]\nname = \"v1\"\nat = [0.0, 2.0, 1.0]\n\
                    [[gauge]]\nname = \"p1\"\nat = [0.5, 2.0, 1.4]\nfollows = \"v1\"\n\
                    [[button]]\nname = \"call\"\nat = [2.0, 2.0, 1.0]\nopens = \"main\"\n\
                    [[stairs]]\nat = [-3.0, 0.0]\n\
                    [[light]]\nsun = 19.0\n";
        let scene = Scene::parse(text).unwrap();
        assert_eq!(scene.doors[0].width, 0.9);
        assert_eq!(scene.stairs[0].steps, 5);
        let again = Scene::parse(&toml::to_string(&scene).unwrap()).unwrap();
        assert_eq!(again, scene);
        // A scene without them writes none.
        let plain = Scene::parse("name = \"Plain\"\nfloor = [4.0, 4.0]\n").unwrap();
        let written = toml::to_string(&plain).unwrap();
        let none = !written.contains("door") && !written.contains("light");
        assert!(none, "{written}");
    }

    #[test]
    fn what_a_button_names_must_be_there() {
        let text = "name = \"Plant\"\nfloor = [10.0, 10.0]\n\
                    [[button]]\nname = \"call\"\nat = [2.0, 2.0, 1.0]\nlift = \"up\"\n";
        let why = Scene::parse(text).unwrap_err().to_string();
        assert_eq!(why, "button 'call': there is no lift 'up' to call");
        let twice = "name = \"Plant\"\nfloor = [10.0, 10.0]\n\
                     [[door]]\nname = \"a\"\nat = [1.0, 0.0]\n\
                     [[door]]\nname = \"A\"\nat = [3.0, 0.0]\n";
        let why = Scene::parse(twice).unwrap_err().to_string();
        assert_eq!(why, "two of the doors are called 'A'");
    }

    #[test]
    fn the_editor_moves_turns_copies_and_removes_things() {
        let mut scene = Scene::parse("name = \"Plant\"\nfloor = [10.0, 10.0]\n").unwrap();
        for kind in ThingKind::ALL {
            let i = scene.add_thing(kind, [1.0, 2.0]);
            let (middle, ..) = scene.thing_box(kind, i).unwrap();
            let there = (middle[0] - 1.0).abs() < 1e-4 && (middle[1] - 2.0).abs() < 1e-4;
            assert!(there, "{kind:?} {middle:?}");
            scene.turn_thing(kind, i, 90.0);
            let (middle, ..) = scene.thing_box(kind, i).unwrap();
            assert!((middle[0] - 1.0).abs() < 1e-4, "{kind:?} {middle:?}");
            assert_eq!(scene.copy_thing(kind, i), Some(i + 1));
        }
        assert_eq!(scene.doors[1].name, "Door 2");
        scene.check().unwrap();
        scene.buttons[0].opens = Some("Door 1".into());
        scene.remove_thing(ThingKind::Door, 0);
        assert_eq!(scene.buttons[0].opens, None);
        assert_eq!(scene.count_of(ThingKind::Door), 1);
    }

    #[test]
    fn nights_are_darker_than_days() {
        assert!((daylight(12.0) - 1.0).abs() < 1e-5);
        assert!(daylight(23.0) < 0.2 && daylight(8.0) > 0.5);
        let up = sun_direction(12.0);
        assert!(up[2] > 0.9, "{up:?}");
    }
}
