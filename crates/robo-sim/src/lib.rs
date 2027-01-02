//! A headless robot simulator. It has no window, no clock and no network: the
//! caller decides when time passes, so runs are repeatable and can go much
//! faster than real time.

mod devices;
mod events;
mod faults;
pub mod live;
mod look;
mod pilot;
mod power;
mod robots;
pub mod scene;
mod skin;
pub mod suite;
mod water;

pub use devices::{Echo, HeadState, Heard, LightState};
pub use events::{EventMemory, Events};
pub use faults::Faults;
pub use live::Live;
pub use look::{Heat, Label, Labels, Look, ROOM, Thing, kind_colour};
pub use pilot::{Pilot, Runner};
pub use power::{BATTERY_EMPTY, BatteryState, Wheels};
pub use robots::{Stroke, ToolView};
pub use scene::Scene;
pub use skin::BodyJoint;

use faults::FaultySensors;
use rapier3d::parry::shape::TypedShape;
use rapier3d::prelude::*;
use robo_brain::Brain;
use robo_msgs::{
    Command, Header, Imu, LaserScan, Lidar, Motors, Odometry, RangeSensor, RobotConfig, RobotKind,
    Sensor, Sensors, Twist, clear::Outline,
};
use robots::{ArmSim, DroneSim, FENCE, GROUND, HELD, LeggedSim, MobileSim, ROBOT, Robot, TOOL};
use scene::{CEILING, FLOOR_GRIP, Names, Surface};
use skin::Skin;
use std::collections::{BTreeMap, HashSet, VecDeque};
use std::f32::consts::{PI, TAU};
use std::ops::Range;

/// Physics steps per second.
pub const STEPS_PER_SECOND: u32 = 240;
/// Odometry and joint states come at 60 Hz, laser scans at 10 Hz.
const STATE_EVERY: u64 = 4;
const SCAN_EVERY: u64 = 24;
/// How far below the floor's top the robot may be, and past its edges, in
/// metres, before it is taken to have left the scene.
const OFF_SCENE: f32 = 0.5;
/// What the user is told when the robot left the scene.
pub const LEFT_SCENE: &str = "The robot left the scene, so it went back to its start.";
/// The most robots that a simulation takes.
pub const MOST_ROBOTS: usize = 24;
/// A robot that rests scans again after this many steps at the most: once a
/// second. See `Simulation::rests`.
const REST_SCAN_EVERY: u64 = STEPS_PER_SECOND as u64;
/// How far a robot that rests may move, in metres, and turn, in radians,
/// before it scans again: less than it trembles on its contacts.
const REST_MOVE: f32 = 0.01;
const REST_TURN: f32 = 0.01;
/// How many height bands `Simulation::true_map` keeps the fixed things of.
const TRUTHS: usize = 4;

pub struct Simulation {
    world: PhysicsWorld,
    /// The robots, the first one first. The methods without a robot's number
    /// are for the first.
    bodies: Vec<Body>,
    walkers: Vec<scene::Walker>,
    /// Doors, valves, lifts and the other things that robots work with.
    things: scene::Things,
    colors: robots::Colors,
    /// The same, to look up quickly.
    palette: ByCollider<[f32; 3]>,
    /// The scene's entries in `colors` come first.
    scenery: usize,
    steps: u64,
    /// That of the first robot's sensors; the others' follow it.
    seed: u64,
    /// The objects whose surface is not plain.
    surfaces: ByCollider<Surface>,
    names: Names,
    /// Which colliders have a name, to look up quickly.
    named: ByCollider<()>,
    /// How warm the objects are that are warmer than the room, in °C.
    warmth: ByCollider<f32>,
    /// Half the floor's size, plus `OFF_SCENE`: a robot is farther from the
    /// middle only when it left the scene.
    edge: [f32; 2],
    /// Measurements from outside, such as a webcam's pictures, that some of
    /// the robots' sensors give instead of their own.
    live: Option<Live>,
    /// Goes up whenever something may have moved: see `moves`.
    moves: u64,
    /// Which of `visuals` belong to bodies that are not fixed: see
    /// `moving_visuals`.
    moving: Vec<usize>,
    /// The cells of the scene's true map that fixed things fill, row by row,
    /// for each height band asked for, by the bits of its lowest and highest
    /// height: see `true_map`. Fixed things stay where they are.
    truths: Vec<([u32; 2], Vec<bool>)>,
    /// The robots' rays, taken out of them in each step to cast them on
    /// several threads: kept to use again.
    casting: Vec<Rays>,
    /// Where the scene is on the Earth.
    geo: scene::Geo,
    /// The scene's water and wind.
    weather: water::Weather,
    /// The seed that the scene's `[randomize]` changed it with.
    randomized: Option<u64>,
    /// How much brighter than usual cameras see, as `[randomize]` says.
    light: f32,
    /// The scene's gases and sounds, for gas sensors and microphones.
    air: scene::Air,
    /// The scene's uneven ground, which robots added later start on too.
    terrain: Option<scene::Terrain>,
}

/// One robot in a simulation, and what is its own.
struct Body {
    robot: Robot,
    radius: f32,
    /// The robot's 3D model, when it differs from the shape used for physics.
    skin: Option<Skin>,
    /// The model of the arm that the robot carries, if any.
    arm_skin: Option<Skin>,
    /// The models of the arms that it carries beside that one.
    more_skins: Vec<Skin>,
    /// Its entries in the simulation's `colors`.
    shapes: Range<usize>,
    noise: Noise,
    sensors: FaultySensors,
    /// The connected 2D laser scanners, in the file's order.
    lidars: Vec<Lidar>,
    /// What they measured, without noise, before their scans are made.
    rays: Rays,
    /// Its pilot says that it has had nothing to do for a while: then it may
    /// rest. See `Simulation::rests`.
    quiet: bool,
    /// It rests: its scanners do not scan in this turn, and their last
    /// scans are sent again.
    skip: bool,
    /// The scans sent with the last measurements were those of before.
    resent: bool,
    /// When its scanners last scanned, in steps, and where its body was then.
    cast: Option<(u64, Pose)>,
    /// The scans made then, while it is `quiet`, to send again.
    kept: Vec<LaserScan>,
    /// Commands on their way to the motors, and when they arrive.
    sent: VecDeque<(f64, Command)>,
    /// How its motors answer, from its robot file.
    motors: Motors,
    /// The robot's velocity at the last IMU reading.
    velocity: Vector,
    /// Where each body of the robot that moves was at the start, to put it
    /// back there if it leaves the scene. Empty for an arm.
    home: Vec<(RigidBodyHandle, Pose)>,
    /// Whether the robot left the scene and was put back at its start since
    /// `take_rescued` was called last.
    rescued: bool,
    /// What its colliders' `user_data` is: see `robots::robot_mark`.
    mark: u128,
    /// The colliders of its bodies, the arm's included.
    parts: Vec<ColliderHandle>,
    /// What its last `Step::Find` found, by its name, and where: x, y, z.
    found: Option<(String, [f64; 3])>,
    /// Its lights, pan-tilt heads, positioning, compass, barometer, touch
    /// sensors and force-torque sensor.
    devices: devices::Devices,
    /// Its battery and its wheel encoders, if its file has them.
    charge: Option<power::Charge>,
    counter: Option<power::Counter>,
    /// For a robot that drives or walks: the cosine of its `max_slope`.
    /// Ground less steep than that is not a wall to its 2D laser scanners.
    gentle: Option<f32>,
    /// How it keeps clear of what is close ahead and behind, as its driver
    /// does, if its `keep_clear` is on and its first laser scanner is on its
    /// body.
    clear: Option<Clear>,
}

/// How a robot whose `keep_clear` is on slows down for what its first laser
/// scanner on its body sees close ahead and behind, as its driver slows the
/// real one down.
struct Clear {
    /// How far to keep clear, in metres.
    keep: f64,
    outline: Outline,
    /// How much room its last scan left ahead and behind, in metres: as the
    /// driver, it knows no more than its scans tell, as often as they come.
    room: [f64; 2],
}

impl Clear {
    fn of(cfg: &RobotConfig) -> Option<Self> {
        let keep = cfg.keep_clear();
        let outline = Outline::of(cfg).filter(|_| keep > 0.0)?;
        Some(Self {
            keep,
            outline,
            room: [f64::INFINITY; 2],
        })
    }
}

impl Body {
    /// Builds a robot made from `cfg` into `world`, at `start`: x, y and its
    /// heading in radians, on `ground` if the scene has uneven ground there.
    /// Its physical shapes go at the end of `colors`. `edge`: the
    /// simulation's.
    fn new(
        cfg: &RobotConfig,
        world: &mut PhysicsWorld,
        start: [f32; 3],
        colors: &mut robots::Colors,
        edge: [f32; 2],
        ground: Option<&scene::Terrain>,
    ) -> anyhow::Result<Self> {
        let first = colors.len();
        let robot = match &cfg.kind {
            RobotKind::Mobile(m) => Robot::Mobile(MobileSim::new(m, world, start, colors)?),
            RobotKind::Drone(d) => Robot::Drone(DroneSim::new(d, world, start, colors)),
            RobotKind::Arm(a) => Robot::Arm(ArmSim::new(a, world, start)?),
            RobotKind::Legged(l) => Robot::Legged(LeggedSim::new(l, world, start, colors)?),
        };
        stand_on(&robot, world, start, ground);
        let skin = Skin::of(cfg)?;
        let devices = devices::Devices::new(cfg);
        // Besides the arms' links: the heads, and the links of the robot's
        // 3D model.
        let fixed = matches!(cfg.kind, RobotKind::Arm(_));
        let model = skin.as_ref().filter(|_| !fixed);
        let model_links = model.into_iter().flat_map(Skin::link_names);
        let others: Vec<&str> = devices.head_names().chain(model_links).collect();
        let arms: Vec<&ArmSim> = robot.arms().collect();
        check_mounts(cfg, &arms, &others, &devices)?;
        let arm_skin = cfg.carried_arm().map(|a| Skin::load(&a.urdf)).transpose()?;
        let more_skins = (cfg.more_arms().iter())
            .map(|a| Skin::load(&a.urdf))
            .collect::<Result<Vec<_>, _>>()?;
        let mut home: Vec<_> = (robot.bodies(world).into_iter())
            .map(|b| (b, *world.bodies[b].position()))
            .collect();
        // A robot that starts out of the scene could not be put back.
        if outside(edge, world.bodies[robot.base().0].translation()) {
            home.clear();
        }
        let mut sensors = FaultySensors::new(1);
        sensors.imu = cfg.imu();
        let mut moving = robot.bodies(world);
        if let Robot::Arm(arm) = &robot {
            moving.extend(arm.bodies());
        }
        let parts = (moving.iter())
            .flat_map(|b| world.bodies[*b].colliders())
            .copied()
            .collect();
        Ok(Self {
            robot,
            radius: suite::radius(cfg),
            skin,
            arm_skin,
            more_skins,
            shapes: first..colors.len(),
            noise: Noise(1),
            sensors,
            lidars: (cfg.lidars().iter())
                .filter(|l| l.connected)
                .cloned()
                .collect(),
            rays: Rays::default(),
            quiet: false,
            skip: false,
            resent: false,
            cast: None,
            kept: Vec::new(),
            sent: VecDeque::new(),
            motors: cfg.motors,
            velocity: Vector::ZERO,
            home,
            rescued: false,
            mark: ROBOT,
            parts,
            found: None,
            devices,
            charge: power::Charge::of(cfg),
            counter: power::Counter::of(cfg, 1),
            gentle: cfg.max_slope().map(|s| s.to_radians().cos() as f32),
            clear: Clear::of(cfg),
        })
    }

    /// Its noise from now on comes from `seed`.
    fn reseed(&mut self, seed: u64) {
        self.noise = Noise::new(seed);
        let (faults, imu) = (self.sensors.faults, self.sensors.imu);
        self.sensors = FaultySensors::new(seed);
        self.sensors.faults = faults;
        self.sensors.imu = imu;
        if let Some(counter) = &mut self.counter {
            counter.reseed(seed);
        }
    }

    /// How many of the simulation's `visuals` are its own.
    fn shown(&self) -> usize {
        // Counted without copying the models' meshes.
        let model = |s: &Skin| s.visuals().size_hint().0;
        let own = self.skin.as_ref().map_or(self.shapes.len(), model);
        let more: usize = self.more_skins.iter().map(model).sum();
        own + self.arm_skin.as_ref().map_or(0, model) + more
    }
}

/// What a robot's laser scanners measure, without noise.
#[derive(Default)]
struct Rays {
    /// What each turning scanner has measured of its turn so far.
    turned: Vec<Vec<f32>>,
    /// What each scanner that does not turn measured at the end of the last
    /// step, with the other robots' on several threads, while `moves` was
    /// `at`: see `Simulation::scan`. Empty for those that turn.
    still: Vec<Vec<f32>>,
    at: Option<u64>,
}

/// Something to draw: a triangle mesh attached to a moving frame.
pub struct Visual {
    pub vertices: Vec<[f32; 3]>,
    pub triangles: Vec<[u32; 3]>,
    pub color: [f32; 3],
}

impl Simulation {
    pub fn new(cfg: &RobotConfig, scene: &Scene) -> anyhow::Result<Self> {
        // A scene with [randomize] is a little different in every start.
        let varied = scene.varied();
        let scene = varied.as_ref().map_or(scene, |(s, _)| s);
        let randomized = varied.as_ref().map(|(_, seed)| *seed);
        let light = randomized.map_or(1.0, |seed| scene.brightness_for(seed));
        let mut world = PhysicsWorld::new();
        world.gravity = Vector::new(0.0, 0.0, -9.81);
        world.integration_parameters.dt = 1.0 / STEPS_PER_SECOND as f32;
        let (walkers, mut colors, surfaces, mut names, warmth) = scene.build(&mut world)?;
        let things = scene.build_things(&mut world, &mut colors, &mut names);
        let scenery = colors.len();
        let edge = scene.floor.map(|f| f / 2.0 + OFF_SCENE);
        let start = scene.start_radians();
        let ground = scene.terrain.as_ref();
        let body = Body::new(cfg, &mut world, start, &mut colors, edge, ground)?;
        scene::fence(&mut world, scene.floor);
        world
            .bodies
            .propagate_modified_body_positions_to_colliders(&mut world.colliders);
        // Rays find only what the broad phase knows, so cameras and scanners
        // can look before the first step. A whole step, because collision
        // detection alone hides new joints and motors from the physics.
        world.step();
        let mut sim = Self {
            world,
            bodies: vec![body],
            walkers,
            things,
            palette: colors.iter().copied().collect(),
            colors,
            scenery,
            steps: 0,
            seed: 1,
            surfaces: surfaces.into_iter().collect(),
            named: names.keys().map(|&id| (id, ())).collect(),
            names,
            warmth: warmth.into_iter().collect(),
            edge,
            live: None,
            moves: 0,
            moving: Vec::new(),
            truths: Vec::new(),
            casting: Vec::new(),
            geo: scene.geo.unwrap_or_default(),
            weather: water::Weather::new(scene.water, scene.wind),
            air: scene::Air::of(scene),
            terrain: scene.terrain.clone(),
            randomized,
            light,
        };
        sim.find_moving();
        Ok(sim)
    }

    /// Adds a robot made from `cfg` to the scene, at `start`: x and y in
    /// metres, and its heading in degrees, as a scene's start. Returns its
    /// number; the first robot is 0. Robots see each other only with their
    /// sensors.
    pub fn add_robot(&mut self, cfg: &RobotConfig, start: [f32; 3]) -> anyhow::Result<usize> {
        let i = self.bodies.len();
        anyhow::ensure!(
            i < MOST_ROBOTS,
            "a simulation takes up to {MOST_ROBOTS} robots"
        );
        let before: HashSet<RigidBodyHandle> = self.world.bodies.iter().map(|(h, _)| h).collect();
        let first = self.colors.len();
        let at = [start[0], start[1], start[2].to_radians()];
        let ground = self.terrain.as_ref();
        let built = Body::new(
            cfg,
            &mut self.world,
            at,
            &mut self.colors,
            self.edge,
            ground,
        );
        let added: Vec<RigidBodyHandle> = (self.world.bodies.iter())
            .map(|(h, _)| h)
            .filter(|h| !before.contains(h))
            .collect();
        let mut body = match built {
            Ok(body) => body,
            Err(e) => {
                // Takes away what was built of it.
                for h in added {
                    self.world.remove_body(h);
                }
                self.colors.truncate(first);
                return Err(e);
            }
        };
        body.mark = robots::robot_mark(i);
        for &h in &added {
            for &c in self.world.bodies[h].colliders() {
                let collider = &mut self.world.colliders[c];
                if collider.user_data == ROBOT {
                    collider.user_data = body.mark;
                }
                let groups = robots::groups_of(collider.collision_groups(), i);
                collider.set_collision_groups(groups);
            }
        }
        body.sensors.faults = self.bodies[0].sensors.faults;
        body.reseed(robot_seed(self.seed, i));
        self.palette.extend(self.colors[first..].iter().copied());
        self.bodies.push(body);
        self.find_moving();
        self.world
            .bodies
            .propagate_modified_body_positions_to_colliders(&mut self.world.colliders);
        // As in `new`: for the sensors, and for its joints and motors.
        self.world.step();
        self.moves += 1;
        Ok(i)
    }

    /// The seed that the scene's `[randomize]` changed it with at this
    /// start, to make the same start again. None without `[randomize]`.
    pub fn randomize_seed(&self) -> Option<u64> {
        self.randomized
    }

    /// How much brighter than usual the robots' cameras see the scene, as
    /// its `[randomize]` light says: 1 as usual.
    pub fn randomized_light(&self) -> f32 {
        self.light
    }

    /// How many robots there are: 1, and more with `add_robot`.
    pub fn robots(&self) -> usize {
        self.bodies.len()
    }

    /// Lets the sensors that `live` has measurements for give those instead
    /// of their own, or with none, their own again.
    pub fn set_live(&mut self, live: Option<Live>) {
        self.live = live;
    }

    /// The measurements from outside that the sensors give, if any.
    pub fn live(&self) -> Option<&Live> {
        self.live.as_ref()
    }

    /// Call it before the first step. The same seed gives the same run.
    pub fn set_seed(&mut self, seed: u64) {
        self.seed = seed;
        for (i, body) in self.bodies.iter_mut().enumerate() {
            body.reseed(robot_seed(seed, i));
        }
    }

    /// What the sensors of every robot do wrong from now on.
    pub fn set_faults(&mut self, faults: Faults) {
        for body in &mut self.bodies {
            // Commands on their way were sent with the delay of before.
            if body.sensors.faults.command_delay != faults.command_delay {
                body.sent.clear();
            }
            body.sensors.faults = faults;
        }
        // A smooth floor: the floor's grip decides, not the wheels'.
        let floor = self.colors[0].0;
        if let Some(floor) = self.world.colliders.get_mut(floor) {
            let rule = match faults.slip > 0.0 {
                true => CoefficientCombineRule::Min,
                false => CoefficientCombineRule::Average,
            };
            floor.set_friction(FLOOR_GRIP * (1.0 - faults.slip as f32));
            floor.set_friction_combine_rule(rule);
        }
    }

    /// The scene's water, if it has `[water]`, for the app to draw.
    pub fn water(&self) -> Option<scene::Water> {
        self.weather.water()
    }

    /// The size of the floor, which is centred on 0, in metres.
    pub fn floor(&self) -> [f32; 2] {
        let floor = self.colors[0].0;
        match self.world.colliders[floor].shape().as_cuboid() {
            Some(c) => [c.half_extents.x * 2.0, c.half_extents.y * 2.0],
            None => [0.0; 2],
        }
    }

    /// Whether `at`, x and y, is on the floor.
    pub fn on_floor(&self, at: [f32; 2]) -> bool {
        let [fx, fy] = self.floor();
        at[0].abs() <= fx / 2.0 && at[1].abs() <= fy / 2.0
    }

    /// Whether the robot left the scene, and was put back at its start, since
    /// this was called last. Tell the user: `LEFT_SCENE`.
    pub fn take_rescued(&mut self) -> bool {
        self.take_rescued_of(0)
    }

    /// The same, for the `i`th robot. False for a robot that is not there.
    pub fn take_rescued_of(&mut self, i: usize) -> bool {
        let body = self.bodies.get_mut(i);
        body.is_some_and(|b| std::mem::take(&mut b.rescued))
    }

    /// Whether the `i`th robot is out of the scene: below the floor, past its
    /// edges, above the lid, or lost to the physics. Cheap, for every step.
    fn left_scene(&self, i: usize) -> bool {
        let body = &self.bodies[i];
        if body.home.is_empty() {
            return false;
        }
        let at = self.world.bodies[body.robot.base().0].translation();
        outside(self.edge, at)
    }

    /// Puts the `i`th robot back where it started, standing still.
    fn go_home(&mut self, i: usize) {
        let body = &mut self.bodies[i];
        for &(handle, pose) in &body.home {
            let moved = &mut self.world.bodies[handle];
            moved.set_position(pose, true);
            moved.set_linvel(Vector::ZERO, true);
            moved.set_angvel(Vector::ZERO, true);
        }
        let robot = &body.robot;
        for arm in robot.carried().into_iter().chain(robot.more_arms()) {
            arm.still(&mut self.world);
        }
        self.world
            .bodies
            .propagate_modified_body_positions_to_colliders(&mut self.world.colliders);
        body.velocity = Vector::ZERO;
        // Commands on their way, and the last one, were for where it was.
        body.sent.clear();
        body.robot.halt();
        body.rescued = true;
        self.moves += 1;
    }

    /// Whether things move by themselves, such as people, or a lift.
    pub fn is_lively(&self) -> bool {
        !self.walkers.is_empty() || self.things.lively()
    }

    /// Whether nothing moves: no people walk, and every body that can move
    /// stands still. Robots that hover or balance seldom are.
    pub fn at_rest(&self) -> bool {
        // In m/s and rad/s. Slower than this cannot be seen, and contacts make
        // bodies tremble a little, more on some computers than on others.
        const STILL: f32 = 0.01;
        self.walkers.is_empty()
            && !self.things.lively()
            && self.world.bodies.iter().all(|(_, body)| {
                !body.is_dynamic()
                    || (body.linvel().length() < STILL && body.angvel().length() < STILL)
            })
    }

    /// A walking robot sits down if `sit`, or else stands up again, in a
    /// second or so. False for other robots, which cannot.
    pub fn set_sitting(&mut self, sit: bool) -> bool {
        self.set_sitting_of(0, sit)
    }

    /// The same, for the `i`th robot.
    pub fn set_sitting_of(&mut self, i: usize, sit: bool) -> bool {
        match &mut self.bodies[i].robot {
            Robot::Legged(r) => {
                r.sit(sit);
                self.moves += 1;
                true
            }
            _ => false,
        }
    }

    /// Whether a walking robot sits, or is sitting down.
    pub fn sitting(&self) -> bool {
        self.sitting_of(0)
    }

    /// The same, for the `i`th robot.
    pub fn sitting_of(&self, i: usize) -> bool {
        matches!(&self.bodies[i].robot, Robot::Legged(r) if r.sits())
    }

    /// How far a walking robot's body has gone down to sit, in metres. 0 for
    /// other robots.
    pub fn sunk(&self) -> f32 {
        self.sunk_of(0)
    }

    /// The same, for the `i`th robot.
    pub fn sunk_of(&self, i: usize) -> f32 {
        match &self.bodies[i].robot {
            Robot::Legged(r) => r.sunk(),
            _ => 0.0,
        }
    }

    /// Whether a walking robot has sat down or stood up, as it was told.
    /// Other robots always have.
    pub fn settled(&self) -> bool {
        self.settled_of(0)
    }

    /// The same, for the `i`th robot.
    pub fn settled_of(&self, i: usize) -> bool {
        match &self.bodies[i].robot {
            Robot::Legged(r) => r.settled(),
            _ => true,
        }
    }

    /// A walking robot without a 3D model is drawn as its box, which gets
    /// lower while it sits: which of `visuals` that is, and how much of its
    /// height it has now, from 0 to 1. None for other robots.
    pub fn squash(&self) -> Option<(usize, f32)> {
        self.squash_of(0)
    }

    /// The same, for the `i`th robot.
    pub fn squash_of(&self, i: usize) -> Option<(usize, f32)> {
        let body = &self.bodies[i];
        let Robot::Legged(r) = &body.robot else {
            return None;
        };
        let (shape, share) = r.squash();
        let at = self.plain(body).iter().position(|(id, _)| *id == shape)?;
        Some((self.robot_shapes_of(i).start + at, share))
    }

    /// Simulated seconds since the start.
    pub fn time(&self) -> f64 {
        self.steps as f64 / STEPS_PER_SECOND as f64
    }

    pub fn command(&mut self, cmd: &Command) -> anyhow::Result<()> {
        self.command_to(0, cmd)
    }

    /// Sends `cmd` to the `i`th robot.
    pub fn command_to(&mut self, i: usize, cmd: &Command) -> anyhow::Result<()> {
        let now = self.time();
        let body = &mut self.bodies[i];
        if body.sensors.cut_off(now) {
            // Lost on the way.
            return Ok(());
        }
        let cmd = body.sensors.sloppy(&answered(&body.motors, cmd));
        // The robot's own delay, and a fault's on top.
        let delay = body.motors.response_delay + body.sensors.faults.command_delay;
        if delay > 0.0 {
            // A command that it cannot take fails now, as without a delay.
            body.robot.check(&cmd)?;
            body.sent.push_back((now + delay, cmd));
            return Ok(());
        }
        body.robot.command(&cmd, now)
    }

    /// Advances by one physics step and returns the measurements that are due
    /// of the first robot. The other robots' are dropped: see `step_all`.
    pub fn step(&mut self) -> Option<Sensors> {
        self.step_world();
        let first = self.measure(0);
        for i in 1..self.bodies.len() {
            self.measure(i);
        }
        first
    }

    /// Advances by one physics step and returns the measurements that are due
    /// of each robot, the first one first.
    pub fn step_all(&mut self) -> Vec<Option<Sensors>> {
        self.step_world();
        (0..self.bodies.len()).map(|i| self.measure(i)).collect()
    }

    /// Advances by one physics step: the robots' motors, the people, the
    /// physics, and the turning laser scanners.
    fn step_world(&mut self) {
        let now = self.time();
        for body in &mut self.bodies {
            // Commands that arrive while the connection is cut off are lost.
            let lost = body.sensors.cut_off(now);
            // An empty battery stops the robot.
            if body.charge.as_ref().is_some_and(power::Charge::flat) {
                body.sent.clear();
                body.robot.halt();
            }
            while body.sent.front().is_some_and(|(due, _)| *due <= now + 1e-9)
                && let Some((_, cmd)) = body.sent.pop_front()
            {
                // It was checked when it was sent, but an arm's tool may have
                // changed since: then it is dropped.
                if !lost {
                    let _ = body.robot.command(&cmd, now);
                }
            }
            let clear = body.clear.as_ref().map(|c| (c.room, c.keep));
            body.robot
                .actuate(&mut self.world, now, body.motors.speed_up, clear);
        }
        // Water and wind, after the motors, which clear the forces of before.
        let robots = self.bodies.iter_mut().map(|b| &mut b.robot);
        self.weather.act(&mut self.world, robots, now);
        // People make way for the first robot only.
        let first = &self.bodies[0];
        let robot = self.world.bodies[first.robot.base().0].translation();
        let dt = 1.0 / STEPS_PER_SECOND as f32;
        for w in &mut self.walkers {
            w.step(&mut self.world, dt, (robot, first.radius));
        }
        // Doors, buttons, lifts and the rest, when the scene has them.
        if self.things.any() {
            let robots = self.bodies.iter().map(|b| b.robot.base().0);
            self.things.step(&mut self.world, dt, robots);
        }
        self.world.step();
        self.moves += 1;
        self.run_power(dt);
        for i in 0..self.bodies.len() {
            if self.left_scene(i) {
                self.go_home(i);
            }
        }
        self.steps += 1;
        self.animate(1.0 / STEPS_PER_SECOND as f32);
        self.cast_scanners();
    }

    /// The measurements of the `i`th robot that are due after a step.
    fn measure(&mut self, i: usize) -> Option<Sensors> {
        if !self.steps.is_multiple_of(STATE_EVERY) {
            return None;
        }
        let now = self.time();
        let header = |frame| Header::new(now, frame);
        let mut out = Sensors::default();
        if let Robot::Arm(arm) = &self.bodies[i].robot {
            out.joints = Some(arm.state(&self.world, header("")));
            return Some(self.bodies[i].sensors.deliver(out, now));
        }
        if let Some(arm) = self.bodies[i].robot.carried() {
            let mut joints = arm.state(&self.world, header(""));
            // The other arms' joints, by "<arm name>/<joint>".
            for more in self.bodies[i].robot.more_arms() {
                let state = more.state(&self.world, header(""));
                joints.name.extend(state.name);
                joints.position.extend(state.position);
                joints.velocity.extend(state.velocity);
            }
            out.joints = Some(joints);
        }
        let mut odom = Odometry {
            header: header("odom"),
            ..self.truth_of(i)
        };
        let tick = STATE_EVERY as f32 / STEPS_PER_SECOND as f32;
        self.bodies[i].sensors.disturb_odom(&mut odom);
        out.odom = Some(odom);
        out.imu = self.imu(i, tick, Header::new(now, "imu"));
        if out.imu.is_some()
            && let Some(live) = &self.live
            && let Some(imu) = live.imu_of(i, Header::new(now, "imu"))
        {
            out.imu = Some(imu);
        }
        if let Robot::Mobile(m) = &self.bodies[i].robot
            && m.cfg.bumper
        {
            out.bumper = Some(self.robot_touches_obstacle_of(i));
        }
        if self.steps.is_multiple_of(SCAN_EVERY) {
            self.bodies[i].resent = self.bodies[i].skip;
            if self.bodies[i].skip {
                self.scan_again(i, &mut out);
            } else {
                self.scan_all(i, &mut out);
            }
            out.ranges = self.ranges(i);
        }
        let out = self.bodies[i].sensors.deliver(out, now);
        // What the driver of a robot that keeps clear goes by: the scans
        // that arrive.
        if let Some(clear) = &mut self.bodies[i].clear
            && let Some(scan) = &out.scan
        {
            clear.room = clear.outline.room(scan);
        }
        Some(out)
    }

    /// What the `i`th robot's laser scanners measured in their last turn,
    /// into `out`: the first as `scan`, the others by name. The brain uses
    /// all of them that are on the robot's body. Kept to send again while
    /// the robot is `quiet`.
    fn scan_all(&mut self, i: usize, out: &mut Sensors) {
        let lidars = std::mem::take(&mut self.bodies[i].lidars);
        let mut kept = std::mem::take(&mut self.bodies[i].kept);
        kept.clear();
        let keep = self.bodies[i].quiet;
        for (k, lidar) in lidars.iter().enumerate() {
            let mut scan = self.scan(i, lidar, k);
            self.bodies[i].sensors.disturb_scan(&mut scan);
            // A real scanner's scan, stamped as the simulated one.
            if let Some(live) = &self.live
                && let Some(real) = live.scan_of(i, &lidar.name, scan.header.clone())
            {
                scan = real;
            }
            if keep {
                kept.push(scan.clone());
            }
            if k == 0 {
                out.scan = Some(scan);
            } else {
                out.scans.insert(lidar.name.clone(), scan);
            }
        }
        let body = &mut self.bodies[i];
        body.lidars = lidars;
        body.kept = kept;
        let base = *self.world.bodies[body.robot.base().0].position();
        body.cast = Some((self.steps, base));
    }

    /// The `i`th robot's last scans again, into `out`, stamped as new ones:
    /// it rests.
    fn scan_again(&self, i: usize, out: &mut Sensors) {
        let body = &self.bodies[i];
        for (k, (lidar, kept)) in body.lidars.iter().zip(&body.kept).enumerate() {
            let stamp = match lidar.spinning {
                true => (self.steps + 1 - SCAN_EVERY) as f64 / STEPS_PER_SECOND as f64,
                false => self.time(),
            };
            let mut scan = kept.clone();
            scan.header = Header::new(stamp, "");
            scan.header.frame_id.clone_from(&kept.header.frame_id);
            if k == 0 {
                out.scan = Some(scan);
            } else {
                out.scans.insert(lidar.name.clone(), scan);
            }
        }
    }

    /// Whether the robot of `body` rests, so that its laser scanners need not
    /// scan in the turn that starts now, but send their last scans again:
    /// its pilot says that it has had nothing to do for a while, nothing
    /// comes from outside and nothing goes wrong, no scanner sits on its
    /// arm, it has not moved since they last scanned, and that was less than
    /// `REST_SCAN_EVERY` steps ago. Things around it that move are then seen
    /// once a second.
    fn rests(&self, body: &Body) -> bool {
        let Some((when, at)) = body.cast else {
            return false;
        };
        let base = self.world.bodies[body.robot.base().0].position();
        let still = (base.translation - at.translation).length() < REST_MOVE
            && base.rotation.angle_between(at.rotation) < REST_TURN;
        // The step at whose end this turn's scans are due.
        let due = self.steps - 1 + SCAN_EVERY;
        body.quiet
            && still
            && due - when < REST_SCAN_EVERY
            && self.live.is_none()
            && body.sensors.faults == Faults::default()
            && !body.lidars.is_empty()
            && body.kept.len() == body.lidars.len()
            && body.lidars.iter().all(|l| l.on.is_none())
    }

    /// What the `i`th robot's IMU measures now, if it has one. `tick`:
    /// seconds since the last reading.
    fn imu(&mut self, i: usize, tick: f32, header: Header) -> Option<Imu> {
        let own = &mut self.bodies[i];
        let body = &self.world.bodies[own.robot.base().0];
        let (velocity, back) = (body.linvel(), body.position().rotation.inverse());
        let accel = (velocity - own.velocity) / tick + Vector::Z * 9.81;
        let turning = back * body.angvel();
        own.velocity = velocity;
        let (turning, accel) = own.sensors.imu(turning, back * accel, tick)?;
        let cfg = own.sensors.imu?;
        let mut unknown = [0.0; 9];
        unknown[0] = -1.0;
        Some(Imu {
            header,
            orientation: [0.0, 0.0, 0.0, 1.0],
            orientation_covariance: unknown,
            angular_velocity: turning.to_array().map(f64::from),
            angular_velocity_covariance: diagonal(cfg.noise),
            linear_acceleration: accel.to_array().map(f64::from),
            linear_acceleration_covariance: diagonal(cfg.accel_noise),
        })
    }

    /// Picks the robot up and puts it down `by` metres further, turned by
    /// `turn` rad. Its odometry does not notice: the robot is lost.
    pub fn carry(&mut self, by: [f32; 2], turn: f32) {
        self.carry_of(0, by, turn);
    }

    /// The same, for the `i`th robot.
    pub fn carry_of(&mut self, i: usize, by: [f32; 2], turn: f32) {
        let body = &mut self.bodies[i];
        let from = self.world.bodies[body.robot.base().0].translation();
        let to = from + Vector::new(by[0], by[1], 0.0);
        let moved =
            Pose::from_parts(to, Rotation::from_rotation_z(turn)) * Pose::from_translation(-from);
        for handle in body.robot.bodies(&self.world) {
            let part = &mut self.world.bodies[handle];
            let mut pose = moved * *part.position();
            pose.rotation = pose.rotation.normalize();
            part.set_position(pose, true);
            part.set_linvel(Vector::ZERO, true);
            part.set_angvel(Vector::ZERO, true);
        }
        let robot = &body.robot;
        for arm in robot.carried().into_iter().chain(robot.more_arms()) {
            arm.still(&mut self.world);
        }
        self.world
            .bodies
            .propagate_modified_body_positions_to_colliders(&mut self.world.colliders);
        body.sensors.carried(moved);
        // Set down still, so the IMU feels no jolt.
        body.velocity = Vector::ZERO;
        // As after a rescue: it sets off slowly, on new commands only.
        body.sent.clear();
        body.robot.halt();
        self.moves += 1;
    }

    /// Moves the simulated robot to where a real one says it is, without any
    /// physics: a digital twin. Do not mix with `step`.
    pub fn mirror(&mut self, measured: &Sensors) {
        self.mirror_of(0, measured);
    }

    /// The same for the `i`th robot, one of several real ones. Nothing
    /// happens for a robot that is not there.
    pub fn mirror_of(&mut self, i: usize, measured: &Sensors) {
        let Some(body) = self.bodies.get_mut(i) else {
            return;
        };
        let robot = &mut body.robot;
        // Counts in `moves` only if the real robot said where it is.
        let mut moved = false;
        if let Some(odom) = &measured.odom {
            let (base, height) = robot.base();
            let p = odom.pose.position.map(|v| v as f32);
            let q = odom.pose.orientation.map(|v| v as f32);
            let rot = Rotation::from_array(q);
            if rot.length_squared() > 0.5 && p.iter().all(|v| v.is_finite()) {
                let rot = rot.normalize();
                let at = Vector::from(p) + rot * Vector::new(0.0, 0.0, height);
                let shift =
                    Pose::from_parts(at, rot) * self.world.bodies[base].position().inverse();
                for body in robot.bodies(&self.world) {
                    let body = &mut self.world.bodies[body];
                    let mut pose = shift * *body.position();
                    // Rounding errors would grow with every message.
                    pose.rotation = pose.rotation.normalize();
                    body.set_position(pose, true);
                }
                moved = true;
            }
        }
        if let (Some(joints), Some(arm)) = (&measured.joints, robot.arm_mut()) {
            arm.show(&mut self.world, joints);
            moved = true;
        }
        if !moved {
            return;
        }
        self.world
            .bodies
            .propagate_modified_body_positions_to_colliders(&mut self.world.colliders);
        self.moves += 1;
    }

    /// Where the robot really is.
    pub fn truth(&self) -> Odometry {
        self.truth_of(0)
    }

    /// Where the `i`th robot really is.
    pub fn truth_of(&self, i: usize) -> Odometry {
        let (body, _) = self.bodies[i].robot.base();
        let body = &self.world.bodies[body];
        let rot = *body.rotation();
        Odometry {
            child_frame_id: "base_link".into(),
            pose: self.pose_of(i),
            twist: Twist {
                linear: (rot.inverse() * body.linvel()).to_array().map(f64::from),
                angular: (rot.inverse() * body.angvel()).to_array().map(f64::from),
            },
            ..Default::default()
        }
    }

    /// Where the `i`th robot really is: the pose of `truth_of` alone, which
    /// costs less, for every frame.
    pub fn pose_of(&self, i: usize) -> robo_msgs::Pose {
        let (body, height) = self.bodies[i].robot.base();
        let body = &self.world.bodies[body];
        let at = body.position() * Vector::new(0.0, 0.0, -height);
        robo_msgs::Pose {
            position: at.to_array().map(f64::from),
            orientation: body.rotation().to_array().map(f64::from),
        }
    }

    /// Goes up whenever something may have moved: with every step, and
    /// whenever a robot is put somewhere, sits or stands, follows a real
    /// one, or is added. While it stays the same, so do `poses`.
    pub fn moves(&self) -> u64 {
        self.moves
    }

    /// Casts the rays of every robot's laser scanners that are due in this
    /// step, the robots' on several threads when there are many: each
    /// turning scanner's share of its turn, and at the end of the turn, all
    /// rays of those that do not turn. A robot that rests casts none.
    fn cast_scanners(&mut self) {
        // Steps into the turn, from 1 to SCAN_EVERY, when it is complete.
        let into = (self.steps - 1) % SCAN_EVERY + 1;
        if into == 1 {
            let mut bodies = std::mem::take(&mut self.bodies);
            for body in &mut bodies {
                body.skip = self.rests(body);
            }
            self.bodies = bodies;
        }
        let due = into == SCAN_EVERY;
        let mut rays = 0;
        let mut all = std::mem::take(&mut self.casting);
        all.clear();
        for body in &mut self.bodies {
            if !body.skip {
                let each = |l: &Lidar| match l.spinning {
                    true => l.rays.div_ceil(SCAN_EVERY as usize),
                    false if due => l.rays,
                    false => 0,
                };
                rays += body.lidars.iter().map(each).sum::<usize>();
            }
            all.push(std::mem::take(&mut body.rays));
        }
        let sim = &*self;
        look::each_in_parallel(&mut all, rays, |i, r| sim.turn_scanner(i, into, r));
        for (body, rays) in self.bodies.iter_mut().zip(all.drain(..)) {
            body.rays = rays;
        }
        self.casting = all;
    }

    /// Adds to `rays` what the `i`th robot's scanners measure `into` their
    /// turn: a turning one measures its rays one after the other, in each
    /// step the share of its turn, from where the robot is then. One that
    /// does not turn measures all at the end of the turn.
    fn turn_scanner(&self, i: usize, into: u64, rays: &mut Rays) {
        let body = &self.bodies[i];
        rays.turned.resize(body.lidars.len(), Vec::new());
        rays.still.resize(body.lidars.len(), Vec::new());
        rays.at = None;
        if body.skip {
            return;
        }
        let due = into == SCAN_EVERY;
        for (k, lidar) in body.lidars.iter().enumerate() {
            if lidar.spinning {
                let turned = &mut rays.turned[k];
                if into == 1 {
                    turned.clear();
                }
                let until = lidar.rays * into as usize / SCAN_EVERY as usize;
                let from = turned.len().min(until);
                self.cast(i, lidar, from..until, turned);
            } else if due {
                let still = &mut rays.still[k];
                still.clear();
                still.reserve(lidar.rays);
                self.cast(i, lidar, 0..lidar.rays, still);
            }
        }
        if due {
            rays.at = Some(self.moves);
        }
    }

    /// What `lidar`'s rays `which`, on the `i`th robot, measure now, without
    /// noise: added to `out`.
    fn cast(&self, i: usize, lidar: &Lidar, which: Range<usize>, out: &mut Vec<f32>) {
        let (origin, turn) = self.mount(i, lidar.on.as_deref(), lidar.position);
        let stops = |h: ColliderHandle, c: &Collider| self.stops_light(i, h, c);
        let query = self
            .world
            .query_pipeline_with_filter(QueryFilter::new().predicate(&stops));
        let (start, step) = fan(lidar);
        // Ground that the robot drives or walks on is no wall.
        let gentle = self.bodies[i].gentle.filter(|_| self.terrain.is_some());
        let range = lidar.range as f32;
        out.extend(which.map(|k| {
            let a = start + k as f32 * step;
            let ray = Ray::new(origin, turn * Vector::new(a.cos(), a.sin(), 0.0));
            let hit = match gentle {
                None => query.cast_ray(&ray, range, true),
                Some(least) => match query.cast_ray_and_get_normal(&ray, range, true) {
                    Some((h, hit)) if !self.drivable(h, hit.normal, least) => {
                        Some((h, hit.time_of_impact))
                    }
                    _ => None,
                },
            };
            match hit {
                Some((h, d)) if self.reflects(h) => d,
                _ => f32::INFINITY,
            }
        }));
    }

    /// What `lidar` on the `i`th robot measures now, without noise and
    /// without a step: a distance for each ray, from its first, in metres,
    /// infinite where nothing is in range. Empty without that robot.
    pub fn ranges_now_of(&self, i: usize, lidar: &Lidar) -> Vec<f32> {
        let mut out = Vec::with_capacity(lidar.rays);
        if i < self.bodies.len() {
            self.cast(i, lidar, 0..lidar.rays, &mut out);
        }
        out
    }

    /// Whether an upright cylinder of `radius` around `at` stays clear of all
    /// but the floor and the first robot. With `meshes`, only 3D models count.
    pub(crate) fn has_room(&self, at: [f32; 2], radius: f32, meshes: bool) -> bool {
        self.has_room_of(0, at, radius, meshes)
    }

    /// The same, for the `i`th robot: the other robots count.
    pub(crate) fn has_room_of(&self, i: usize, at: [f32; 2], radius: f32, meshes: bool) -> bool {
        const TALL: f32 = 1.0;
        let floor = self.colors[0].0;
        let own = self.bodies[i].mark;
        // Uneven ground is gone on, like the floor.
        let counts = |h: ColliderHandle, c: &Collider| {
            let other = h != floor && c.user_data != own && c.user_data != GROUND;
            other && (!meshes || c.shape().as_trimesh().is_some())
        };
        let query = self
            .world
            .query_pipeline_with_filter(QueryFilter::new().predicate(&counts));
        let shape = scene::upright_cylinder(radius, TALL);
        // Just above the floor, so that only what stands on it counts.
        let pose = Pose::from_translation(Vector::new(at[0], at[1], 0.05 + TALL / 2.0));
        query.intersect_shape(pose, &*shape).next().is_none()
    }

    /// The scene as a map, as if it were known exactly: a cell is a wall where
    /// something that does not walk is between `low` and `high` metres above
    /// the floor. For `MapMethod::Known`. Robots are not in it. What fixed
    /// things fill is worked out once for each height band; things that can
    /// be pushed are where they are now.
    pub fn true_map(&mut self, low: f32, high: f32) -> anyhow::Result<robo_brain::GridMap> {
        let cell = robo_brain::CELL as f32;
        let size = self.floor().map(|f| (f / cell).ceil() as usize);
        // A floor too large for a map would take too much memory.
        anyhow::ensure!(
            size.iter().all(|&n| n <= robo_brain::MOST_CELLS),
            "The floor is too large for a known map"
        );
        let corner = size.map(|n| -(n as f32) * cell / 2.0);
        let band = [low.to_bits(), high.to_bits()];
        let known = self.truths.iter().position(|(b, _)| *b == band);
        let k = match known {
            Some(k) => k,
            None => {
                let mut fixed = vec![false; size[0] * size[1]];
                self.fill_walls([low, high], (corner, size), false, &mut fixed);
                if self.truths.len() >= TRUTHS {
                    self.truths.remove(0);
                }
                self.truths.push((band, fixed));
                self.truths.len() - 1
            }
        };
        let mut walls = self.truths[k].1.clone();
        self.fill_walls([low, high], (corner, size), true, &mut walls);
        let wall = |col: usize, row: usize| Some(walls[row * size[0] + col]);
        robo_brain::GridMap::drawn(corner.map(f64::from), size, f64::from(cell), wall)
    }

    /// Marks in `walls` the cells of the true map, row by row, that things
    /// fill between `band`'s heights above the floor: the fixed things, or
    /// with `loose`, those that can be pushed, only around where they are.
    /// `grid`: the map's corner, x and y, and its size in cells.
    fn fill_walls(
        &self,
        band: [f32; 2],
        grid: ([f32; 2], [usize; 2]),
        loose: bool,
        walls: &mut [bool],
    ) {
        let ([low, high], (corner, size)) = (band, grid);
        let floor = self.colors[0].0;
        let bodies = &self.world.bodies;
        let counts = |h: ColliderHandle, c: &Collider| {
            let pushed = c.parent().is_some_and(|b| bodies[b].is_dynamic());
            h != floor
                && !robots::is_robot(c.user_data)
                && c.user_data != HELD
                && c.user_data != FENCE
                && c.user_data != GROUND
                && c.parent().is_none_or(|b| !bodies[b].is_kinematic())
                && pushed == loose
        };
        let query = self
            .world
            .query_pipeline_with_filter(QueryFilter::new().predicate(&counts));
        let cell = robo_brain::CELL as f32;
        let shape = SharedShape::cuboid(cell / 2.0, cell / 2.0, (high - low) / 2.0);
        let middle = (low + high) / 2.0;
        let mut fill = |cols: Range<usize>, rows: Range<usize>| {
            for row in rows {
                for col in cols.clone() {
                    let x = corner[0] + (col as f32 + 0.5) * cell;
                    let y = corner[1] + (row as f32 + 0.5) * cell;
                    let pose = Pose::from_translation(Vector::new(x, y, middle));
                    if query.intersect_shape(pose, &*shape).next().is_some() {
                        walls[row * size[0] + col] = true;
                    }
                }
            }
        };
        if !loose {
            fill(0..size[0], 0..size[1]);
            return;
        }
        // The cells that each one's box touches, and one more around.
        let span = |from: f32, to: f32, i: usize| {
            let first = ((from - corner[i]) / cell).floor() - 1.0;
            let last = ((to - corner[i]) / cell).ceil() + 1.0;
            let n = size[i] as f32;
            first.clamp(0.0, n) as usize..last.clamp(0.0, n) as usize
        };
        for (h, c) in self.world.colliders.iter() {
            if counts(h, c) {
                let aabb = c.compute_aabb();
                let cols = span(aabb.mins.x, aabb.maxs.x, 0);
                let rows = span(aabb.mins.y, aabb.maxs.y, 1);
                fill(cols, rows);
            }
        }
    }

    /// Whether the light of a laser or camera on the `i`th robot stops at
    /// this collider: not at that robot itself, not at glass, and not at the
    /// fences around the floor, which are not there for sensors. Other robots
    /// are seen.
    fn stops_light(&self, i: usize, handle: ColliderHandle, c: &Collider) -> bool {
        let seen = c.user_data != self.bodies[i].mark && c.user_data != FENCE;
        seen && self.surfaces.get(handle) != Some(Surface::Glass)
    }

    /// Whether a 2D laser scanner's ray hit uneven ground where it is gentle
    /// enough to drive or walk on: where its `normal` is nearer upright than
    /// `least`, the cosine of the robot's `max_slope`.
    fn drivable(&self, handle: ColliderHandle, normal: Vector, least: f32) -> bool {
        self.world.colliders[handle].user_data == GROUND && normal.z.abs() >= least
    }

    /// Whether a laser or depth camera gets its light back from it.
    fn reflects(&self, handle: ColliderHandle) -> bool {
        self.surfaces.get(handle) != Some(Surface::Dark)
    }

    /// What the `i`th robot's `which`th connected scanner measured in its
    /// last turn.
    fn scan(&mut self, i: usize, lidar: &Lidar, which: usize) -> LaserScan {
        let scan_time = SCAN_EVERY as f32 / STEPS_PER_SECOND as f32;
        let (start, step) = fan(lidar);
        // As real drivers do, a turning scanner's scan is stamped with when
        // its first ray was measured, and says how long each ray took.
        let (mut ranges, stamp, time_increment) = if lidar.spinning {
            let first = self.steps + 1 - SCAN_EVERY;
            let stamp = first as f64 / STEPS_PER_SECOND as f64;
            let ranges = std::mem::take(&mut self.bodies[i].rays.turned[which]);
            (ranges, stamp, scan_time / lidar.rays as f32)
        } else {
            // Cast at the end of the step with the other robots' scanners,
            // unless something moved since.
            let rays = &mut self.bodies[i].rays;
            let ready = rays.at == Some(self.moves) && rays.still[which].len() == lidar.rays;
            let mut ranges = match ready {
                true => std::mem::take(&mut rays.still[which]),
                false => Vec::with_capacity(lidar.rays),
            };
            if !ready {
                self.cast(i, lidar, 0..lidar.rays, &mut ranges);
            }
            (ranges, self.time(), 0.0)
        };
        // A turn that began before the start lacks its first rays.
        ranges.resize(lidar.rays, f32::INFINITY);
        let noise = &mut self.bodies[i].noise;
        // A noisy reading stays within what the scanner can measure.
        let (low, high) = (lidar.min_range as f32, lidar.range as f32);
        for r in ranges.iter_mut().filter(|r| r.is_finite()) {
            *r = (*r + noise.gauss() * lidar.noise as f32).max(low).min(high);
        }
        let mut header = Header::new(stamp, "");
        header.frame_id = match which {
            0 => "laser".to_owned(),
            _ => format!("laser_{}", lidar.name),
        };
        LaserScan {
            header,
            angle_min: start,
            angle_max: start + step * (lidar.rays - 1) as f32,
            angle_increment: step,
            time_increment,
            scan_time,
            range_min: lidar.min_range as f32,
            range_max: lidar.range as f32,
            ranges,
            ..Default::default()
        }
    }

    /// What the `i`th robot's range sensors measure now: the nearest thing in
    /// each one's cone. Sound comes back from glass and dark things, light
    /// does not.
    fn ranges(&mut self, i: usize) -> Vec<robo_msgs::Range> {
        let mut noise = std::mem::replace(&mut self.bodies[i].noise, Noise(0));
        let out = self.ranges_with(i, &mut noise);
        self.bodies[i].noise = noise;
        out
    }

    /// The same, with the robot's `noise`.
    fn ranges_with(&self, i: usize, noise: &mut Noise) -> Vec<robo_msgs::Range> {
        let sensors: &[RangeSensor] = self.bodies[i].robot.ranges();
        let now = self.time();
        let own = self.bodies[i].mark;
        let mut out = Vec::new();
        for (n, sensor) in sensors.iter().enumerate().filter(|(_, s)| s.connected) {
            let (fov, near, far) = sensor.reach();
            let light = sensor.kind.is_light();
            let (origin, rotation) = self.mount(i, sensor.on.as_deref(), sensor.position);
            let yaw = Rotation::from_rotation_z(sensor.yaw.to_radians() as f32);
            let tilt = Rotation::from_rotation_y(sensor.tilt.to_radians() as f32);
            let turn = rotation * yaw * tilt;
            // The floor counts only for a sensor that looks down at it.
            let floor = self.colors[0].0;
            let stops = |h: ColliderHandle, c: &Collider| {
                let floor_ok = h != floor || sensor.tilt > 0.0;
                let there = c.user_data != own && c.user_data != FENCE;
                floor_ok && there && (!light || self.stops_light(i, h, c))
            };
            let query = self
                .world
                .query_pipeline_with_filter(QueryFilter::new().predicate(&stops));
            // The middle of the cone, and eight rays around its edge.
            let wide = (fov.to_radians() as f32 / 2.0).tan();
            let rays = (0..9).map(|k| {
                let around = k as f32 * TAU / 8.0;
                let edge = if k == 0 { 0.0 } else { wide };
                let ray = Vector::new(1.0, edge * around.cos(), edge * around.sin());
                ray.normalize()
            });
            let nearest = rays
                .filter_map(|ray| {
                    let ray = Ray::new(origin, turn * ray);
                    let (h, d) = query.cast_ray(&ray, far as f32, true)?;
                    (!light || self.reflects(h)).then_some(d)
                })
                .fold(f32::INFINITY, f32::min);
            let spread = if light { 0.02 } else { 0.01 };
            // Something nearer than the sensor's minimum reads as the
            // minimum: too close, not nothing there.
            let range = if nearest < near as f32 {
                near as f32
            } else if nearest.is_finite() {
                let wobble = noise.gauss();
                (nearest * (1.0 + spread * wobble)).max(near as f32)
            } else {
                f32::INFINITY
            };
            let mut header = Header::new(now, "");
            header.frame_id = format!("range_{n}");
            out.push(robo_msgs::Range {
                header,
                radiation_type: if light {
                    robo_msgs::Range::INFRARED
                } else {
                    robo_msgs::Range::ULTRASOUND
                },
                field_of_view: fov.to_radians() as f32,
                min_range: near as f32,
                max_range: far as f32,
                range,
            });
        }
        out
    }

    /// True while the robot touches something other than the floor. What its
    /// gripper holds does not count.
    pub fn robot_touches_obstacle(&self) -> bool {
        self.robot_touches_obstacle_of(0)
    }

    /// The same, for the `i`th robot. Other robots count.
    pub fn robot_touches_obstacle_of(&self, i: usize) -> bool {
        let floor = self.colors[0].0;
        let own = self.bodies[i].mark;
        let mark = |h: ColliderHandle| self.world.colliders[h].user_data;
        let robot = |h| mark(h) == own;
        // Only the pairs of its own colliders: much fewer than all.
        let parts = self.bodies[i].parts.iter().filter(|c| robot(**c));
        let mut pairs = parts.flat_map(|c| self.world.contact_pairs_with(*c));
        pairs.any(|p| {
            p.has_any_active_contact()
                && robot(p.collider1) != robot(p.collider2)
                && mark(p.collider1) != HELD
                && mark(p.collider2) != HELD
                && p.collider1 != floor
                && p.collider2 != floor
        })
    }

    /// Moves the legs. `step` does this by itself; call it after `mirror`.
    /// Counts in `moves` only if legs moved.
    pub fn animate(&mut self, dt: f32) {
        let mut moved = false;
        for body in &mut self.bodies {
            let (base, _) = body.robot.base();
            if let Some(skin) = &mut body.skin {
                moved |= skin.animate(self.world.bodies[base].position(), dt);
            }
            moved |= body.devices.turn(dt);
        }
        if moved {
            self.moves += 1;
        }
    }

    /// The 3D model of the `i`th robot, when it has one that can take body
    /// poses: not an arm's.
    fn body_skin(&self, i: usize) -> Option<&Skin> {
        let body = self.bodies.get(i)?;
        match body.robot {
            Robot::Arm(_) => None,
            _ => body.skin.as_ref(),
        }
    }

    /// The moving joints of the `i`th robot's 3D model, where they are now
    /// in the world: none for arms or robots without a model.
    pub fn body_joints_of(&self, i: usize) -> Vec<BodyJoint> {
        let Some(skin) = self.body_skin(i) else {
            return Vec::new();
        };
        let (base, height) = self.bodies[i].robot.base();
        let at = self.world.bodies[base].position();
        skin.joints(at, height, self.sunk_of(i))
    }

    /// Holds the joints of the `i`th robot's 3D model at these angles, in
    /// rad by name, the others at rest; with None, all go back to rest. They
    /// get there in up to a second as the simulation steps or animates. Only
    /// the model moves: the physics keeps its shape. Nothing for arms or
    /// robots without a model.
    pub fn hold_body_of(&mut self, i: usize, angles: Option<BTreeMap<String, f64>>) {
        let Some(body) = self.bodies.get_mut(i) else {
            return;
        };
        if matches!(body.robot, Robot::Arm(_)) {
            return;
        }
        if let Some(skin) = &mut body.skin {
            skin.hold(angles);
            self.moves += 1;
        }
    }

    /// The angles that the `i`th robot's model is held at now, by name:
    /// empty when none are.
    pub fn held_body_of(&self, i: usize) -> BTreeMap<String, f64> {
        let held = self.body_skin(i).map(Skin::held);
        held.cloned().unwrap_or_default()
    }

    /// Whether the joints of the `i`th robot's model are where they are
    /// held: see `hold_body_of`.
    pub(crate) fn body_arrived_of(&self, i: usize) -> bool {
        self.body_skin(i).is_none_or(Skin::arrived)
    }

    /// Whether every robot's 3D model is where its joints are held: none is
    /// still on its way to a body pose.
    pub fn bodies_arrived(&self) -> bool {
        (0..self.bodies.len()).all(|i| self.body_arrived_of(i))
    }

    /// The thing that the `i`th robot's last `Step::Find` found, by its
    /// name, and where its middle is: x, y and z. None before one did, and
    /// while it looks again.
    pub fn found_of(&self, i: usize) -> Option<(String, [f64; 3])> {
        self.bodies.get(i)?.found.clone()
    }

    /// The physical shapes of the scene, or of a robot, that are drawn as
    /// they are: none of a robot with a 3D model.
    fn plain(&self, body: &Body) -> &[(ColliderHandle, [f32; 3])] {
        match body.skin {
            Some(_) => &[],
            None => &self.colors[body.shapes.clone()],
        }
    }

    /// Where the things with this name are, such as "crate": x and y.
    pub fn found(&self, name: &str) -> Vec<[f64; 2]> {
        (self.names.iter())
            .filter(|(_, n)| n.eq_ignore_ascii_case(name))
            .filter_map(|(id, _)| self.world.colliders.get(*id))
            .map(|c| {
                let [x, y, _] = c.position().translation.to_array();
                [x, y].map(f64::from)
            })
            .collect()
    }

    /// The shapes of everything in the world. They never change; see `poses`.
    pub fn visuals(&self) -> Vec<Visual> {
        let scene = self.colors[..self.scenery].iter();
        let mut out: Vec<Visual> = scene.map(|s| self.shaped(s)).collect();
        for body in &self.bodies {
            self.visuals_into(body, &mut out);
        }
        out
    }

    /// The shapes of the `i`th robot alone: those of `visuals` in
    /// `robot_shapes_of(i)`, in the same order, as `poses_of` gives their
    /// poses. To show one robot again, such as a ghost of it.
    pub fn visuals_of(&self, i: usize) -> Vec<Visual> {
        let mut out = Vec::with_capacity(self.bodies[i].shown());
        self.visuals_into(&self.bodies[i], &mut out);
        out
    }

    /// A physical shape in `colors`, to draw.
    fn shaped(&self, &(id, color): &(ColliderHandle, [f32; 3])) -> Visual {
        let mut v = Visual {
            vertices: Vec::new(),
            triangles: Vec::new(),
            color,
        };
        let shape = self.world.colliders[id].shape();
        triangulate(shape, Pose::IDENTITY, &mut v.vertices, &mut v.triangles);
        v
    }

    /// Adds the shapes of `body` to `out`, as `visuals` gives them.
    fn visuals_into(&self, body: &Body, out: &mut Vec<Visual>) {
        out.extend(self.plain(body).iter().map(|s| self.shaped(s)));
        out.extend(body.skin.iter().flat_map(Skin::visuals));
        out.extend(body.arm_skin.iter().flat_map(Skin::visuals));
        out.extend(body.more_skins.iter().flat_map(Skin::visuals));
    }

    /// Which of `visuals` and `poses` belong to bodies that are not fixed,
    /// in their order: the scene's people and things that can be pushed,
    /// then all of the robots'. The others never move, so they need not be
    /// placed again. Costs nothing.
    pub fn moving_visuals(&self) -> &[usize] {
        &self.moving
    }

    /// Where the `k`th of `visuals` is now: the same as `poses()[k]`, but
    /// without working out the others. Cheap for the scene's visuals; for a
    /// robot's, `poses_of` gives all of them for the cost of one.
    pub fn pose_of_visual(&self, k: usize) -> ([f32; 3], [f32; 4]) {
        if k < self.scenery {
            return self.placed(self.colors[k].0);
        }
        let mut first = self.scenery;
        for (i, body) in self.bodies.iter().enumerate() {
            let shown = body.shown();
            if k < first + shown {
                return self.poses_of(i)[k - first];
            }
            first += shown;
        }
        panic!("there is no visual {k}, only {first}");
    }

    /// Finds which of `visuals` belong to bodies that are not fixed: see
    /// `moving_visuals`.
    fn find_moving(&mut self) {
        let (bodies, colliders) = (&self.world.bodies, &self.world.colliders);
        let moves = |k: &usize| {
            let parent = colliders[self.colors[*k].0].parent();
            parent.is_some_and(|b| !bodies[b].is_fixed())
        };
        let shown: usize = self.bodies.iter().map(Body::shown).sum();
        let robots = self.scenery..self.scenery + shown;
        self.moving = (0..self.scenery).filter(moves).chain(robots).collect();
    }

    /// The tool on an arm: which one, whether it is on, and where it is. Of
    /// an arm robot, or of the arm that a robot carries.
    pub fn tool(&self) -> Option<ToolView> {
        self.tool_of(0)
    }

    /// The same, for the `i`th robot.
    pub fn tool_of(&self, i: usize) -> Option<ToolView> {
        let arm = self.bodies[i].robot.arm()?;
        Some(arm.view(&self.world))
    }

    /// Where the tool point of the arm is now, in the world. z is up.
    pub fn tool_point(&self) -> Option<[f64; 3]> {
        self.tool_point_of(0)
    }

    /// The same, for the `i`th robot.
    pub fn tool_point_of(&self, i: usize) -> Option<[f64; 3]> {
        let tool = self.bodies[i].robot.arm()?.tool(&self.world);
        Some(tool.translation.to_array().map(f64::from))
    }

    /// How many arms the `i`th robot has: an arm robot one, a robot that
    /// carries arms its first and the others in its file's `more_arms`.
    pub fn arms_of(&self, i: usize) -> usize {
        self.bodies.get(i).map_or(0, |b| b.robot.arms().count())
    }

    /// The tool on the `i`th robot's arm number `arm`, 0 for the first, as
    /// `tool_of` gives it.
    pub fn arm_tool_of(&self, i: usize, arm: usize) -> Option<ToolView> {
        let arm = self.bodies.get(i)?.robot.arm_at(arm)?;
        Some(arm.view(&self.world))
    }

    /// Where the tool point of the `i`th robot's arm number `arm` is now,
    /// in the world, as `tool_point_of` gives it.
    pub fn arm_tool_point_of(&self, i: usize, arm: usize) -> Option<[f64; 3]> {
        let tool = self.bodies.get(i)?.robot.arm_at(arm)?.tool(&self.world);
        Some(tool.translation.to_array().map(f64::from))
    }

    /// The joints of the `i`th robot's arm number `arm` now, by the names
    /// that its URDF gives them: without the arm's name in front, as the
    /// measurements have them for the arms beside the first.
    pub fn arm_joints_of(&self, i: usize, arm: usize) -> Option<robo_msgs::JointState> {
        let arm = self.bodies.get(i)?.robot.arm_at(arm)?;
        let mut state = arm.state(&self.world, Header::new(self.time(), ""));
        let cut = match arm.name() {
            "" => 0,
            name => name.len() + 1,
        };
        for name in &mut state.name {
            name.replace_range(..cut.min(name.len()), "");
        }
        Some(state)
    }

    /// Moves the `i`th robot's arm number `arm`, 0 for the first, to the
    /// joint angles `q`, from its base to its tool, in `seconds`: joint by
    /// joint, without keeping clear of anything. It goes as a command, late
    /// or lost as the robot's commands are.
    pub fn move_arm_of(
        &mut self,
        i: usize,
        arm: usize,
        q: &[f64],
        seconds: f64,
    ) -> anyhow::Result<()> {
        let trajectory = self.arm_of(i, arm)?.trajectory_to(q, seconds)?;
        self.command_to(i, &Command::Trajectory(trajectory))
    }

    /// Moves it to the joint angles that it starts with, as `move_arm_of`.
    pub fn arm_home_of(&mut self, i: usize, arm: usize, seconds: f64) -> anyhow::Result<()> {
        let home = self.arm_of(i, arm)?.home().to_vec();
        self.move_arm_of(i, arm, &home, seconds)
    }

    /// Turns the tool of the `i`th robot's arm number `arm` on, or off, at
    /// the next step: closes a gripper or opens it, and so on.
    pub fn arm_tool_on_of(&mut self, i: usize, arm: usize, on: bool) -> anyhow::Result<()> {
        self.arm_mut_of(i, arm)?.grip(on)
    }

    /// Fits the `i`th robot's arm number `arm` with its tool called `name`,
    /// at the next step.
    pub fn arm_use_tool_of(
        &mut self,
        i: usize,
        arm: usize,
        name: robo_msgs::ToolName,
    ) -> anyhow::Result<()> {
        self.arm_mut_of(i, arm)?.use_tool(name)
    }

    fn arm_of(&self, i: usize, arm: usize) -> anyhow::Result<&ArmSim> {
        let found = self.bodies.get(i).and_then(|b| b.robot.arm_at(arm));
        found.ok_or_else(|| no_arm(i, arm))
    }

    fn arm_mut_of(&mut self, i: usize, arm: usize) -> anyhow::Result<&mut ArmSim> {
        let robot = &mut self.bodies.get_mut(i).ok_or_else(|| no_arm(i, arm))?.robot;
        robot.arm_at_mut(arm).ok_or_else(|| no_arm(i, arm))
    }

    /// Where a link of the robot's arm is in the world now, z up: its
    /// position, and its rotation as x, y, z, w. "tool" is the tool point.
    /// None without an arm, or when the arm has no such link. Sensors with
    /// `on` sit there.
    pub fn link_place(&self, link: &str) -> Option<([f32; 3], [f32; 4])> {
        self.link_place_of(0, link)
    }

    /// The same, for the `i`th robot. Also a pan-tilt head, turned as it is
    /// now, or a link of the robot's 3D model.
    pub fn link_place_of(&self, i: usize, link: &str) -> Option<([f32; 3], [f32; 4])> {
        let at = self.frame_of(i, link)?;
        Some((at.translation.to_array(), at.rotation.to_array()))
    }

    /// The names that a sensor's `on` may take: "tool" for the tool point,
    /// then the links of the robot's arm, in the URDF's order. Empty without
    /// an arm.
    pub fn mounts(&self) -> Vec<&str> {
        self.mounts_of(0)
    }

    /// The same, for the `i`th robot: also the arms that a robot carries,
    /// those beside its first as "left/tool" and "left/Link6".
    pub fn mounts_of(&self, i: usize) -> Vec<&str> {
        let Some(body) = self.bodies.get(i) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for arm in body.robot.arms() {
            out.push(arm.tool_label());
            out.extend(arm.mounts());
        }
        out
    }

    /// The shapes of the tool on an arm, to draw at `ToolView::link`: none
    /// for a tool that has a model file of its own, or whose fingers are part
    /// of the arm's model. They change only when the tool does.
    pub fn tool_visuals(&self) -> Vec<Visual> {
        self.tool_visuals_of(0)
    }

    /// The same, for the `i`th robot.
    pub fn tool_visuals_of(&self, i: usize) -> Vec<Visual> {
        let arm = self.bodies[i].robot.arm();
        arm.map_or(Vec::new(), ArmSim::tool_visuals)
    }

    /// The lines that an arm's pen or torch left on surfaces, as they are
    /// shown: they never move.
    pub fn drawn(&self) -> &[Stroke] {
        self.drawn_of(0)
    }

    /// The same, for the `i`th robot.
    pub fn drawn_of(&self, i: usize) -> &[Stroke] {
        match self.bodies[i].robot.arm() {
            Some(arm) => arm.drawn(),
            None => &[],
        }
    }

    /// Position and rotation (x, y, z, w) of every visual, in the same order.
    /// z is up.
    pub fn poses(&self) -> Vec<([f32; 3], [f32; 4])> {
        let shaped = |&(id, _): &(ColliderHandle, [f32; 3])| self.placed(id);
        let mut out: Vec<_> = self.colors[..self.scenery].iter().map(shaped).collect();
        for body in &self.bodies {
            self.poses_into(body, &mut out);
        }
        out
    }

    /// The same, of the `i`th robot's visuals only: those of `poses` in
    /// `robot_shapes_of(i)`. Much cheaper, for one robot.
    pub fn poses_of(&self, i: usize) -> Vec<([f32; 3], [f32; 4])> {
        let mut out = Vec::with_capacity(self.bodies[i].shown());
        self.poses_into(&self.bodies[i], &mut out);
        out
    }

    /// Where a collider is now: position, and rotation as x, y, z, w.
    fn placed(&self, id: ColliderHandle) -> ([f32; 3], [f32; 4]) {
        pair(*self.world.colliders[id].position())
    }

    /// Adds the poses of `body`'s visuals to `out`, as `poses` gives them.
    fn poses_into(&self, body: &Body, out: &mut Vec<([f32; 3], [f32; 4])>) {
        let bodies = &self.world.bodies;
        out.extend(self.plain(body).iter().map(|&(id, _)| self.placed(id)));
        let skin = body.skin.as_ref().map_or(Vec::new(), |skin| {
            if let Robot::Arm(arm) = &body.robot {
                skin.place(&links(arm, bodies))
            } else {
                let (base, height) = body.robot.base();
                let sunk = match &body.robot {
                    Robot::Legged(r) => r.sunk(),
                    _ => 0.0,
                };
                skin.pose(bodies[base].position(), height, sunk)
            }
        });
        out.extend(skin.into_iter().map(pair));
        if let (Some(skin), Some(arm)) = (&body.arm_skin, body.robot.carried()) {
            out.extend(skin.place(&links(arm, bodies)).into_iter().map(pair));
        }
        for (skin, arm) in body.more_skins.iter().zip(body.robot.more_arms()) {
            out.extend(skin.place(&links(arm, bodies)).into_iter().map(pair));
        }
    }

    /// Which of `visuals` and `poses` are the robot's own shapes: its
    /// physical shapes or its 3D model, then the model of the arm that it
    /// carries. The scene's shapes come before them.
    pub fn robot_shapes(&self) -> Range<usize> {
        self.robot_shapes_of(0)
    }

    /// The same, for the `i`th robot. The robots' shapes follow each other in
    /// their order.
    pub fn robot_shapes_of(&self, i: usize) -> Range<usize> {
        let before: usize = self.bodies[..i].iter().map(Body::shown).sum();
        let start = self.scenery + before;
        start..start + self.bodies[i].shown()
    }
}

/// Why the `i`th robot cannot move its arm number `arm`.
fn no_arm(i: usize, arm: usize) -> anyhow::Error {
    anyhow::anyhow!("robot {i} has no arm number {arm}")
}

/// A pose as a position, and a rotation as x, y, z, w.
/// The seed of the `i`th robot's noise: `seed` for the first. Neighbouring
/// seeds do not share robots' noise, as with `seed + i` they would.
fn robot_seed(seed: u64, i: usize) -> u64 {
    seed ^ (i as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
}

/// `cmd` as motors that answer as `motors` say carry it out: a velocity
/// goes farther or less far, and turns more or less, than told.
fn answered(motors: &Motors, cmd: &Command) -> Command {
    let mut cmd = cmd.clone();
    if let Command::Velocity(t) = &mut cmd {
        for v in &mut t.linear {
            *v *= motors.speed_scale;
        }
        t.angular[2] *= motors.turn_scale;
    }
    cmd
}

fn pair(p: Pose) -> ([f32; 3], [f32; 4]) {
    (p.translation.to_array(), p.rotation.to_array())
}

/// Where each link of `arm` is now. Links without a body have nothing to
/// show.
fn links(arm: &ArmSim, bodies: &RigidBodySet) -> Vec<Pose> {
    (arm.links.iter())
        .map(|b| b.map_or(Pose::IDENTITY, |b| *bodies[b].position()))
        .collect()
}

/// Every sensor that sits on a link of the robot's arms names one that is
/// there: of the arm robot, or of the arms that a robot carries.
/// `others`: what else sensors, lights and heads may sit on, the pan-tilt
/// heads and the links of the robot's 3D model.
fn check_mounts(
    cfg: &RobotConfig,
    arms: &[&ArmSim],
    others: &[&str],
    devices: &devices::Devices,
) -> anyhow::Result<()> {
    check_on("camera", cfg.cameras(), arms, others)?;
    check_on("thermal camera", cfg.thermals(), arms, others)?;
    check_on("lidar", cfg.lidars(), arms, others)?;
    check_on("3D lidar", cfg.lidars_3d(), arms, others)?;
    check_on("range sensor", cfg.ranges(), arms, others)?;
    for (kind, name, on) in devices.mounts() {
        check_place(kind, name, on, arms, others)?;
    }
    for c in cfg.event_cameras() {
        if let Some(on) = c.on.as_deref() {
            check_place("event camera", c.called(), on, arms, others)?;
        }
    }
    Ok(())
}

/// Each of `all`, sensors of one kind, that sits on something: see
/// `check_place`.
fn check_on<T: Sensor>(
    kind: &str,
    all: &[T],
    arms: &[&ArmSim],
    others: &[&str],
) -> anyhow::Result<()> {
    for s in all {
        if let Some(link) = s.on() {
            check_place(kind, s.name(), link, arms, others)?;
        }
    }
    Ok(())
}

/// That the `kind` called `name` sits on something that is there: a link
/// of one of `arms`, "tool" or "Link6" of the first, "left/tool" or
/// "left/Link6" of the one called "left", or one of `others`.
fn check_place(
    kind: &str,
    name: &str,
    link: &str,
    arms: &[&ArmSim],
    others: &[&str],
) -> anyhow::Result<()> {
    let there = |a: &&ArmSim| link == a.tool_label() || a.mounts().any(|m| m == link);
    if arms.iter().any(there) || others.contains(&link) {
        return Ok(());
    }
    let mut links: Vec<&str> = arms.iter().copied().flat_map(ArmSim::mounts).collect();
    links.extend(others);
    let tool = if arms.is_empty() {
        String::new()
    } else {
        format!(", and \"{TOOL}\" for the tool point")
    };
    anyhow::bail!(
        "the {kind} '{name}' is on = \"{link}\", but the robot has nothing of that name to \
         sit on. It has {}{tool}.",
        links.join(", ")
    );
}

/// How high above the floor the top of the body of the robot made from
/// `cfg` is at `at`, x and y in metres from its centre, as it stands, from
/// its 3D model: where an arm or a sensor sits on it. None without a model,
/// or where the model's body is not.
pub fn body_top(cfg: &RobotConfig, at: [f64; 2]) -> Option<f64> {
    let skin = Skin::of(cfg).ok().flatten()?;
    skin.top_at(at.map(|v| v as f32)).map(f64::from)
}

fn triangulate(
    shape: &dyn Shape,
    at: Pose,
    vertices: &mut Vec<[f32; 3]>,
    triangles: &mut Vec<[u32; 3]>,
) {
    let (v, t) = match shape.as_typed_shape() {
        TypedShape::Ball(s) => s.to_trimesh(24, 12),
        TypedShape::Cuboid(s) => s.to_trimesh(),
        TypedShape::Cylinder(s) => s.to_trimesh(32),
        TypedShape::Cone(s) => s.to_trimesh(32),
        TypedShape::Capsule(s) => s.to_trimesh(24, 12),
        TypedShape::ConvexPolyhedron(s) => s.to_trimesh(),
        TypedShape::TriMesh(s) => (s.vertices().to_vec(), s.indices().to_vec()),
        TypedShape::Compound(s) => {
            for (pose, part) in s.shapes() {
                triangulate(&**part, at * *pose, vertices, triangles);
            }
            return;
        }
        _ => return,
    };
    let first = vertices.len() as u32;
    vertices.extend(v.into_iter().map(|p| (at * p).to_array()));
    triangles.extend(t.into_iter().map(|t| t.map(|i| i + first)));
}

/// How far above uneven ground a robot that starts on it is put, in metres,
/// so that it settles onto it.
const SET_DOWN: f32 = 0.01;

/// Puts `robot`, just built at `start` on the floor, on `ground` there
/// instead, if the scene has uneven ground there: as high as the ground,
/// and a robot that drives or walks tilted as the ground slopes, from its
/// first step. Arms stay where they are.
fn stand_on(
    robot: &Robot,
    world: &mut PhysicsWorld,
    start: [f32; 3],
    ground: Option<&scene::Terrain>,
) {
    let at = [start[0], start[1]];
    let Some(high) = ground.and_then(|g| g.height_at(at)) else {
        return;
    };
    let tilt = match (robot, ground.and_then(|g| g.slope_at(at))) {
        (Robot::Arm(_), _) => return,
        (Robot::Mobile(_) | Robot::Legged(_), Some([sx, sy])) => {
            Rotation::from_rotation_arc(Vector::Z, Vector::new(-sx, -sy, 1.0).normalize())
        }
        _ => Rotation::IDENTITY,
    };
    let floor = Vector::new(at[0], at[1], 0.0);
    let on = Vector::new(at[0], at[1], high + SET_DOWN);
    let moved = Pose::from_parts(on, tilt) * Pose::from_translation(-floor);
    for handle in robot.bodies(world) {
        let part = &mut world.bodies[handle];
        let mut pose = moved * *part.position();
        pose.rotation = pose.rotation.normalize();
        part.set_position(pose, true);
    }
}

/// Whether `at` is out of the scene whose `edge` is the `Simulation`'s:
/// below the floor, past its edges, above the lid, or not a number.
fn outside(edge: [f32; 2], at: Vector) -> bool {
    // Not a number fails every comparison.
    let inside = at.x.abs() <= edge[0]
        && at.y.abs() <= edge[1]
        && at.z >= -OFF_SCENE
        && at.z <= CEILING + OFF_SCENE;
    !inside
}

/// Where a scanner's first ray points, and the angle between its rays: all
/// the way around from behind, or across its view from the right.
fn fan(lidar: &Lidar) -> (f32, f32) {
    let wide = lidar.fov.to_radians() as f32;
    if wide >= TAU - 1e-4 {
        (-PI, TAU / lidar.rays as f32)
    } else {
        (-wide / 2.0, wide / (lidar.rays - 1).max(1) as f32)
    }
}

/// A covariance with the same spread on every axis.
fn diagonal(sd: f64) -> [f64; 9] {
    let mut c = [0.0; 9];
    for i in [0, 4, 8] {
        c[i] = sd * sd;
    }
    c
}

/// Gives a brain what only the simulation knows, if its `[navigation]` asks
/// for it: the scene's true map. Returns whether it is to be told the true
/// position as well.
fn give_truth(
    brain: &mut dyn Brain,
    cfg: &RobotConfig,
    sim: &mut Simulation,
) -> anyhow::Result<bool> {
    let nav = cfg.navigation;
    if nav.mapping == robo_msgs::MapMethod::Known
        && let Some([low, high]) = in_the_way(cfg)
    {
        brain.set_map(sim.true_map(low, high)?);
    }
    Ok(nav.localization == robo_msgs::Localization::Perfect)
}

/// Between which heights above the floor things are in the robot's way: up
/// to its top, or around a drone's cruise height. None for arms.
fn in_the_way(cfg: &RobotConfig) -> Option<[f32; 2]> {
    let [low, high] = match &cfg.kind {
        RobotKind::Mobile(m) => [0.05, m.size[2] + 0.4 * m.wheel_radius],
        RobotKind::Legged(l) => [0.05, l.size[2]],
        RobotKind::Drone(d) => [d.cruise_height - 0.4, d.cruise_height + 0.4],
        RobotKind::Arm(_) => return None,
    };
    Some([low.max(0.05) as f32, high as f32])
}

/// Something known of some colliders, found by the index of a collider's
/// handle: much quicker than a hash map, for the lookups of every ray.
struct ByCollider<T>(Vec<Option<(u32, T)>>);

impl<T: Copy> ByCollider<T> {
    /// What is known of `handle`, if anything.
    fn get(&self, handle: ColliderHandle) -> Option<T> {
        let (index, generation) = handle.into_raw_parts();
        match self.0.get(index as usize) {
            Some(&Some((known, value))) if known == generation => Some(value),
            _ => None,
        }
    }
}

impl<T: Copy> Extend<(ColliderHandle, T)> for ByCollider<T> {
    fn extend<I: IntoIterator<Item = (ColliderHandle, T)>>(&mut self, all: I) {
        for (handle, value) in all {
            let (index, generation) = handle.into_raw_parts();
            let index = index as usize;
            if self.0.len() <= index {
                self.0.resize(index + 1, None);
            }
            self.0[index] = Some((generation, value));
        }
    }
}

impl<T: Copy> FromIterator<(ColliderHandle, T)> for ByCollider<T> {
    fn from_iter<I: IntoIterator<Item = (ColliderHandle, T)>>(all: I) -> Self {
        let mut out = Self(Vec::new());
        out.extend(all);
        out
    }
}

/// Repeatable sensor noise.
pub(crate) struct Noise(u64);

impl Noise {
    /// Similar seeds give entirely different numbers.
    pub fn new(seed: u64) -> Self {
        let z = seed.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        let z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        Self(z ^ (z >> 31))
    }

    pub fn chance(&mut self, share: f64) -> bool {
        f64::from(self.uniform()) < share
    }

    pub fn uniform(&mut self) -> f32 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.0 >> 40) as f32 + 0.5) / (1u64 << 24) as f32
    }

    pub fn gauss(&mut self) -> f32 {
        (-2.0 * self.uniform().ln()).sqrt() * (TAU * self.uniform()).cos()
    }
}

/// When and how far a robot is carried away, as if somebody had moved it.
pub struct Carry {
    /// In simulated seconds.
    pub(crate) at: f64,
    /// The farthest, in metres.
    pub(crate) far: f32,
    /// Where there is room for the robot.
    pub(crate) scene: Scene,
    pub(crate) random: Noise,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The AMR's own shapes come after the scene's, and are the last ones.
    #[test]
    fn the_robot_shapes_follow_the_scene() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let sim = Simulation::new(&cfg, &scene).unwrap();
        let shapes = sim.robot_shapes();
        assert!(!shapes.is_empty());
        // The floor at least is the scene's.
        assert!(sim.scenery > 0);
        assert_eq!(shapes.start, sim.scenery);
        assert_eq!(shapes.end, sim.visuals().len());
        assert_eq!(shapes.end, sim.poses().len());
    }

    /// One robot's poses are those of all the poses in its range: also of
    /// an arm robot, of one that carries an arm, and of one that sits.
    #[test]
    fn one_robots_poses_are_its_part_of_all() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let load = |name: &str| {
            let file = format!("{root}/robots/{name}.toml");
            RobotConfig::load(file).unwrap()
        };
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let mut sim = Simulation::new(&load("amr"), &scene).unwrap();
        let dog = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.31, 0.4]\nmass = 15.0\n\
                   max_speed = 1.5\nmax_accel = 1.0\nmax_turn = 1.5\n";
        let dog = RobotConfig::parse(dog).unwrap();
        let others = [load("arm6"), load("amr_arm"), dog];
        for (k, cfg) in others.iter().enumerate() {
            let at = [1.5 * (k + 1) as f32 - 3.0, 1.5, 0.0];
            sim.add_robot(cfg, at).unwrap();
        }
        assert!(sim.set_sitting_of(3, true));
        for _ in 0..STEPS_PER_SECOND {
            sim.step();
        }
        assert!(sim.sunk_of(3) > 0.0);
        let all = sim.poses();
        for i in 0..sim.robots() {
            assert_eq!(sim.poses_of(i), all[sim.robot_shapes_of(i)]);
        }
    }

    /// The visuals that move are the robots' and the scene's that are not
    /// fixed, each placed as `poses` places it, and one robot's shapes are
    /// its part of all.
    #[test]
    fn moving_visuals_are_placed_as_all_are() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/warehouse.toml")).unwrap();
        let mut sim = Simulation::new(&cfg, &scene).unwrap();
        sim.add_robot(&cfg, [0.0, 0.0, 0.0]).unwrap();
        for _ in 0..10 {
            sim.step();
        }
        let all = sim.poses();
        let moving = sim.moving_visuals();
        // The floor never moves; every robot's shape does.
        assert!(!moving.contains(&0));
        for i in 0..sim.robots() {
            assert!(sim.robot_shapes_of(i).all(|k| moving.contains(&k)));
        }
        for &k in moving {
            assert_eq!(sim.pose_of_visual(k), all[k]);
        }
        let visuals = sim.visuals();
        let second = sim.visuals_of(1);
        let range = sim.robot_shapes_of(1);
        assert_eq!(second.len(), range.len());
        for (a, b) in second.iter().zip(&visuals[range]) {
            assert_eq!((&a.vertices, a.color), (&b.vertices, b.color));
        }
    }

    /// The true map comes out the same when the fixed things are kept.
    #[test]
    fn the_true_map_is_the_same_when_kept() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/warehouse.toml")).unwrap();
        let mut sim = Simulation::new(&cfg, &scene).unwrap();
        let walls = |sim: &mut Simulation| {
            let map = sim.true_map(0.05, 0.5).unwrap();
            map.occupied().collect::<Vec<_>>()
        };
        let first = walls(&mut sim);
        assert!(!first.is_empty());
        assert_eq!(sim.truths.len(), 1);
        assert_eq!(walls(&mut sim), first);
        assert_eq!(sim.truths.len(), 1);
    }

    /// The count of moves goes up with every step and with a robot carried
    /// away, and the pose alone is that of the whole truth.
    #[test]
    fn moves_are_counted_and_the_pose_is_the_truths() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let mut sim = Simulation::new(&cfg, &scene).unwrap();
        let before = sim.moves();
        sim.step();
        assert!(sim.moves() > before);
        let before = sim.moves();
        sim.carry([0.5, 0.0], 0.3);
        assert!(sim.moves() > before);
        assert_eq!(sim.pose_of(0), sim.truth_of(0).pose);
        assert!(sim.drawn_of(0).is_empty());
        assert!(sim.tool_visuals_of(0).is_empty());
    }

    /// The dense lookup finds what was put in, and nothing for a handle of
    /// the same index from another generation.
    #[test]
    fn by_collider_tells_generations_apart() {
        let a = ColliderHandle::from_raw_parts(3, 0);
        let b = ColliderHandle::from_raw_parts(5, 1);
        let known: ByCollider<f32> = [(a, 1.5), (b, 2.5)].into_iter().collect();
        assert_eq!(known.get(a), Some(1.5));
        assert_eq!(known.get(b), Some(2.5));
        assert_eq!(known.get(ColliderHandle::from_raw_parts(5, 0)), None);
        assert_eq!(known.get(ColliderHandle::from_raw_parts(4, 0)), None);
        assert_eq!(known.get(ColliderHandle::from_raw_parts(9, 0)), None);
    }
}
