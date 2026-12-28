//! A headless robot simulator. It has no window, no clock and no network: the
//! caller decides when time passes, so runs are repeatable and can go much
//! faster than real time.

mod faults;
pub mod live;
mod look;
mod robots;
pub mod scene;
mod skin;
pub mod suite;

pub use faults::Faults;
pub use live::Live;
pub use look::{Heat, Look, ROOM, Thing};
pub use robots::{Stroke, ToolView};
pub use scene::Scene;

use faults::FaultySensors;
use rapier3d::parry::shape::TypedShape;
use rapier3d::prelude::*;
use robo_brain::{Brain, State, make_brain};
use robo_msgs::{
    Camera, Cameras, Command, Header, Imu, LaserScan, Lidar, Odometry, RangeSensor, RobotConfig,
    RobotKind, Sensor, Sensors, Step, Twist, Words,
};
use robots::{ArmSim, DroneSim, FENCE, HELD, LeggedSim, MobileSim, ROBOT, Robot, TOOL};
use scene::{CEILING, FLOOR_GRIP, Names, Surface, Surfaces, Warmth};
use skin::Skin;
use std::collections::{HashMap, VecDeque};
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

pub struct Simulation {
    world: PhysicsWorld,
    robot: Robot,
    walkers: Vec<scene::Walker>,
    /// Of the robot.
    radius: f32,
    colors: robots::Colors,
    /// The same, to look up quickly.
    palette: HashMap<ColliderHandle, [f32; 3]>,
    /// The robot's 3D model, when it differs from the shape used for physics.
    skin: Option<Skin>,
    /// The model of the arm that the robot carries, if any.
    arm_skin: Option<Skin>,
    /// The scene's entries in `colors` come first.
    scenery: usize,
    steps: u64,
    noise: Noise,
    sensors: FaultySensors,
    /// The connected 2D laser scanners, in the file's order.
    lidars: Vec<Lidar>,
    /// What each turning laser scanner has measured of its turn so far.
    turned: Vec<Vec<f32>>,
    /// Commands on their way to the motors, and when they arrive.
    sent: VecDeque<(f64, Command)>,
    surfaces: Surfaces,
    names: Names,
    warmth: Warmth,
    /// The robot's velocity at the last IMU reading.
    velocity: Vector,
    /// Where each body of the robot that moves was at the start, to put it
    /// back there if it leaves the scene. Empty for an arm.
    home: Vec<(RigidBodyHandle, Pose)>,
    /// Half the floor's size, plus `OFF_SCENE`: the robot is farther from
    /// the middle only when it left the scene.
    edge: [f32; 2],
    /// Whether the robot left the scene and was put back at its start since
    /// `take_rescued` was called last.
    rescued: bool,
    /// Measurements from outside, such as a webcam's pictures, that some of
    /// the sensors give instead of their own.
    live: Option<Live>,
}

/// Something to draw: a triangle mesh attached to a moving frame.
pub struct Visual {
    pub vertices: Vec<[f32; 3]>,
    pub triangles: Vec<[u32; 3]>,
    pub color: [f32; 3],
}

impl Simulation {
    pub fn new(cfg: &RobotConfig, scene: &Scene) -> anyhow::Result<Self> {
        let mut world = PhysicsWorld::new();
        world.gravity = Vector::new(0.0, 0.0, -9.81);
        world.integration_parameters.dt = 1.0 / STEPS_PER_SECOND as f32;
        let (walkers, mut colors, surfaces, names, warmth) = scene.build(&mut world)?;
        let scenery = colors.len();
        let start = scene.start_radians();
        let robot = match &cfg.kind {
            RobotKind::Mobile(m) => {
                Robot::Mobile(MobileSim::new(m, &mut world, start, &mut colors)?)
            }
            RobotKind::Drone(d) => Robot::Drone(DroneSim::new(d, &mut world, start, &mut colors)),
            RobotKind::Arm(a) => Robot::Arm(ArmSim::new(a, &mut world, start)?),
            RobotKind::Legged(l) => {
                Robot::Legged(LeggedSim::new(l, &mut world, start, &mut colors)?)
            }
        };
        check_mounts(cfg, robot.arm())?;
        scene::fence(&mut world, scene.floor);
        let skin = Skin::of(cfg)?;
        let arm_skin = cfg.carried_arm().map(|a| Skin::load(&a.urdf)).transpose()?;
        let edge = scene.floor.map(|f| f / 2.0 + OFF_SCENE);
        let mut home: Vec<_> = (robot.bodies(&world).into_iter())
            .map(|b| (b, *world.bodies[b].position()))
            .collect();
        // A robot that starts out of the scene could not be put back.
        if outside(edge, world.bodies[robot.base().0].translation()) {
            home.clear();
        }
        let mut sensors = FaultySensors::new(1);
        sensors.imu = cfg.imu();
        world
            .bodies
            .propagate_modified_body_positions_to_colliders(&mut world.colliders);
        // Rays find only what the broad phase knows, so cameras and scanners
        // can look before the first step. A whole step, because collision
        // detection alone hides new joints and motors from the physics.
        world.step();
        Ok(Self {
            world,
            robot,
            walkers,
            radius: suite::radius(cfg),
            palette: colors.iter().copied().collect(),
            colors,
            skin,
            arm_skin,
            scenery,
            steps: 0,
            noise: Noise(1),
            sensors,
            lidars: (cfg.lidars().iter())
                .filter(|l| l.connected)
                .cloned()
                .collect(),
            turned: Vec::new(),
            sent: VecDeque::new(),
            surfaces,
            names,
            warmth,
            velocity: Vector::ZERO,
            home,
            edge,
            rescued: false,
            live: None,
        })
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
        self.noise = Noise::new(seed);
        let (faults, imu) = (self.sensors.faults, self.sensors.imu);
        self.sensors = FaultySensors::new(seed);
        self.sensors.faults = faults;
        self.sensors.imu = imu;
    }

    /// What the sensors do wrong from now on.
    pub fn set_faults(&mut self, faults: Faults) {
        self.sensors.faults = faults;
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
        std::mem::take(&mut self.rescued)
    }

    /// Whether the robot is out of the scene: below the floor, past its
    /// edges, above the lid, or lost to the physics. Cheap, for every step.
    fn left_scene(&self) -> bool {
        if self.home.is_empty() {
            return false;
        }
        let at = self.world.bodies[self.robot.base().0].translation();
        outside(self.edge, at)
    }

    /// Puts the robot back where it started, standing still.
    fn go_home(&mut self) {
        for &(body, pose) in &self.home {
            let body = &mut self.world.bodies[body];
            body.set_position(pose, true);
            body.set_linvel(Vector::ZERO, true);
            body.set_angvel(Vector::ZERO, true);
        }
        if let Some(arm) = self.robot.carried() {
            arm.still(&mut self.world);
        }
        self.world
            .bodies
            .propagate_modified_body_positions_to_colliders(&mut self.world.colliders);
        self.velocity = Vector::ZERO;
        self.rescued = true;
    }

    /// Whether things move by themselves, such as people.
    pub fn is_lively(&self) -> bool {
        !self.walkers.is_empty()
    }

    /// Whether nothing moves: no people walk, and every body that can move
    /// stands still. Robots that hover or balance seldom are.
    pub fn at_rest(&self) -> bool {
        // In m/s and rad/s. Slower than this cannot be seen, and contacts make
        // bodies tremble a little, more on some computers than on others.
        const STILL: f32 = 0.01;
        self.walkers.is_empty()
            && self.world.bodies.iter().all(|(_, body)| {
                !body.is_dynamic()
                    || (body.linvel().length() < STILL && body.angvel().length() < STILL)
            })
    }

    /// A walking robot sits down if `sit`, or else stands up again, in a
    /// second or so. False for other robots, which cannot.
    pub fn set_sitting(&mut self, sit: bool) -> bool {
        match &mut self.robot {
            Robot::Legged(r) => {
                r.sit(sit);
                true
            }
            _ => false,
        }
    }

    /// Whether a walking robot sits, or is sitting down.
    pub fn sitting(&self) -> bool {
        matches!(&self.robot, Robot::Legged(r) if r.sits())
    }

    /// How far a walking robot's body has gone down to sit, in metres. 0 for
    /// other robots.
    pub fn sunk(&self) -> f32 {
        match &self.robot {
            Robot::Legged(r) => r.sunk(),
            _ => 0.0,
        }
    }

    /// Whether a walking robot has sat down or stood up, as it was told.
    /// Other robots always have.
    pub fn settled(&self) -> bool {
        match &self.robot {
            Robot::Legged(r) => r.settled(),
            _ => true,
        }
    }

    /// A walking robot without a 3D model is drawn as its box, which gets
    /// lower while it sits: which of `visuals` that is, and how much of its
    /// height it has now, from 0 to 1. None for other robots.
    pub fn squash(&self) -> Option<(usize, f32)> {
        let Robot::Legged(r) = &self.robot else {
            return None;
        };
        let (shape, share) = r.squash();
        let i = self.plain().iter().position(|(id, _)| *id == shape)?;
        Some((i, share))
    }

    /// Simulated seconds since the start.
    pub fn time(&self) -> f64 {
        self.steps as f64 / STEPS_PER_SECOND as f64
    }

    pub fn command(&mut self, cmd: &Command) -> anyhow::Result<()> {
        let now = self.time();
        if self.sensors.cut_off(now) {
            // Lost on the way.
            return Ok(());
        }
        let cmd = self.sensors.sloppy(cmd);
        let delay = self.sensors.faults.command_delay;
        if delay > 0.0 {
            self.sent.push_back((now + delay, cmd));
            return Ok(());
        }
        self.robot.command(&cmd, now)
    }

    /// Advances by one physics step and returns the measurements that are due.
    pub fn step(&mut self) -> Option<Sensors> {
        let now = self.time();
        while self.sent.front().is_some_and(|(due, _)| *due <= now + 1e-9)
            && let Some((_, cmd)) = self.sent.pop_front()
        {
            // A late command that the robot does not understand is dropped.
            let _ = self.robot.command(&cmd, now);
        }
        self.robot.actuate(&mut self.world, now);
        let robot = self.world.bodies[self.robot.base().0].translation();
        let dt = 1.0 / STEPS_PER_SECOND as f32;
        for w in &mut self.walkers {
            w.step(&mut self.world, dt, (robot, self.radius));
        }
        self.world.step();
        if self.left_scene() {
            self.go_home();
        }
        self.steps += 1;
        self.animate(1.0 / STEPS_PER_SECOND as f32);
        self.turn_scanner();
        if !self.steps.is_multiple_of(STATE_EVERY) {
            return None;
        }
        let header = |frame| Header::new(self.time(), frame);
        let mut out = Sensors::default();
        if let Robot::Arm(arm) = &self.robot {
            out.joints = Some(arm.state(&self.world, header("")));
            return Some(self.sensors.deliver(out, self.time()));
        }
        if let Some(arm) = self.robot.carried() {
            out.joints = Some(arm.state(&self.world, header("")));
        }
        let mut odom = Odometry {
            header: header("odom"),
            ..self.truth()
        };
        let tick = STATE_EVERY as f32 / STEPS_PER_SECOND as f32;
        self.sensors.disturb_odom(&mut odom);
        out.odom = Some(odom);
        out.imu = self.imu(tick, Header::new(self.time(), "imu"));
        if out.imu.is_some()
            && let Some(live) = &self.live
            && let Some(imu) = live.imu(Header::new(self.time(), "imu"))
        {
            out.imu = Some(imu);
        }
        if let Robot::Mobile(m) = &self.robot
            && m.cfg.bumper
        {
            out.bumper = Some(self.robot_touches_obstacle());
        }
        if self.steps.is_multiple_of(SCAN_EVERY) {
            // The first is the brain's; the others come by name.
            let lidars = std::mem::take(&mut self.lidars);
            for (i, lidar) in lidars.iter().enumerate() {
                let mut scan = self.scan(lidar, i);
                self.sensors.disturb_scan(&mut scan);
                // A real scanner's scan, stamped as the simulated one.
                if let Some(live) = &self.live
                    && let Some(real) = live.scan(&lidar.name, scan.header.clone())
                {
                    scan = real;
                }
                if i == 0 {
                    out.scan = Some(scan);
                } else {
                    out.scans.insert(lidar.name.clone(), scan);
                }
            }
            self.lidars = lidars;
            out.ranges = self.ranges();
        }
        Some(self.sensors.deliver(out, self.time()))
    }

    /// What the IMU measures now, if the robot has one. `tick`: seconds since
    /// the last reading.
    fn imu(&mut self, tick: f32, header: Header) -> Option<Imu> {
        let body = &self.world.bodies[self.robot.base().0];
        let (velocity, back) = (body.linvel(), body.position().rotation.inverse());
        let accel = (velocity - self.velocity) / tick + Vector::Z * 9.81;
        let turning = back * body.angvel();
        self.velocity = velocity;
        let (turning, accel) = self.sensors.imu(turning, back * accel, tick)?;
        let cfg = self.sensors.imu?;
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
        let from = self.world.bodies[self.robot.base().0].translation();
        let to = from + Vector::new(by[0], by[1], 0.0);
        let moved =
            Pose::from_parts(to, Rotation::from_rotation_z(turn)) * Pose::from_translation(-from);
        for body in self.robot.bodies(&self.world) {
            let body = &mut self.world.bodies[body];
            let mut pose = moved * *body.position();
            pose.rotation = pose.rotation.normalize();
            body.set_position(pose, true);
            body.set_linvel(Vector::ZERO, true);
            body.set_angvel(Vector::ZERO, true);
        }
        if let Some(arm) = self.robot.carried() {
            arm.still(&mut self.world);
        }
        self.world
            .bodies
            .propagate_modified_body_positions_to_colliders(&mut self.world.colliders);
        self.sensors.carried(moved);
    }

    /// Moves the simulated robot to where a real one says it is, without any
    /// physics: a digital twin. Do not mix with `step`.
    pub fn mirror(&mut self, measured: &Sensors) {
        if let Some(odom) = &measured.odom {
            let (base, height) = self.robot.base();
            let p = odom.pose.position.map(|v| v as f32);
            let q = odom.pose.orientation.map(|v| v as f32);
            let rot = Rotation::from_array(q);
            if rot.length_squared() > 0.5 && p.iter().all(|v| v.is_finite()) {
                let rot = rot.normalize();
                let at = Vector::from(p) + rot * Vector::new(0.0, 0.0, height);
                let moved =
                    Pose::from_parts(at, rot) * self.world.bodies[base].position().inverse();
                for body in self.robot.bodies(&self.world) {
                    let body = &mut self.world.bodies[body];
                    let mut pose = moved * *body.position();
                    // Rounding errors would grow with every message.
                    pose.rotation = pose.rotation.normalize();
                    body.set_position(pose, true);
                }
            }
        }
        if let (Some(joints), Some(arm)) = (&measured.joints, self.robot.arm_mut()) {
            arm.show(&mut self.world, joints);
        }
        self.world
            .bodies
            .propagate_modified_body_positions_to_colliders(&mut self.world.colliders);
    }

    /// Where the robot really is.
    pub fn truth(&self) -> Odometry {
        let (body, height) = self.robot.base();
        let body = &self.world.bodies[body];
        let rot = *body.rotation();
        let at = body.position() * Vector::new(0.0, 0.0, -height);
        Odometry {
            child_frame_id: "base_link".into(),
            pose: robo_msgs::Pose {
                position: at.to_array().map(f64::from),
                orientation: rot.to_array().map(f64::from),
            },
            twist: Twist {
                linear: (rot.inverse() * body.linvel()).to_array().map(f64::from),
                angular: (rot.inverse() * body.angvel()).to_array().map(f64::from),
            },
            ..Default::default()
        }
    }

    /// A turning laser scanner measures its rays one after the other: in each
    /// step the share of its turn, from where the robot is then.
    fn turn_scanner(&mut self) {
        // Steps into the turn, from 1 to SCAN_EVERY, when it is complete.
        let into = (self.steps - 1) % SCAN_EVERY + 1;
        let mut all = std::mem::take(&mut self.turned);
        all.resize(self.lidars.len(), Vec::new());
        for (lidar, turned) in self.lidars.iter().zip(&mut all) {
            if !lidar.spinning {
                continue;
            }
            if into == 1 {
                turned.clear();
            }
            let until = lidar.rays * into as usize / SCAN_EVERY as usize;
            let from = turned.len().min(until);
            turned.extend(self.cast(lidar, from..until));
        }
        self.turned = all;
    }

    /// What `lidar`'s rays `which` measure now, without noise.
    fn cast(&self, lidar: &Lidar, which: Range<usize>) -> Vec<f32> {
        let (origin, turn) = self.mount(lidar.on.as_deref(), lidar.position);
        let stops = |h: ColliderHandle, c: &Collider| self.stops_light(h, c);
        let query = self
            .world
            .query_pipeline_with_filter(QueryFilter::new().predicate(&stops));
        let (start, step) = fan(lidar);
        which
            .map(|i| {
                let a = start + i as f32 * step;
                let dir = turn * Vector::new(a.cos(), a.sin(), 0.0);
                let hit = query.cast_ray(&Ray::new(origin, dir), lidar.range as f32, true);
                match hit {
                    Some((h, d)) if self.reflects(h) => d,
                    _ => f32::INFINITY,
                }
            })
            .collect()
    }

    /// Whether an upright cylinder of `radius` around `at` stays clear of all
    /// but the floor and the robot. With `meshes`, only 3D models count.
    pub(crate) fn has_room(&self, at: [f32; 2], radius: f32, meshes: bool) -> bool {
        const TALL: f32 = 1.0;
        let floor = self.colors[0].0;
        let counts = |h: ColliderHandle, c: &Collider| {
            h != floor && c.user_data != ROBOT && (!meshes || c.shape().as_trimesh().is_some())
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
    /// the floor. For `MapMethod::Known`.
    pub fn true_map(&self, low: f32, high: f32) -> anyhow::Result<robo_brain::GridMap> {
        let floor = self.colors[0].0;
        let bodies = &self.world.bodies;
        let counts = |h: ColliderHandle, c: &Collider| {
            h != floor
                && c.user_data != ROBOT
                && c.user_data != HELD
                && c.user_data != FENCE
                && c.parent().is_none_or(|b| !bodies[b].is_kinematic())
        };
        let query = self
            .world
            .query_pipeline_with_filter(QueryFilter::new().predicate(&counts));
        let cell = robo_brain::CELL as f32;
        let size = self.floor().map(|f| (f / cell).ceil() as usize);
        let corner = size.map(|n| -(n as f32) * cell / 2.0);
        let shape = SharedShape::cuboid(cell / 2.0, cell / 2.0, (high - low) / 2.0);
        let middle = (low + high) / 2.0;
        let wall = |col: usize, row: usize| {
            let x = corner[0] + (col as f32 + 0.5) * cell;
            let y = corner[1] + (row as f32 + 0.5) * cell;
            let pose = Pose::from_translation(Vector::new(x, y, middle));
            Some(query.intersect_shape(pose, &*shape).next().is_some())
        };
        robo_brain::GridMap::drawn(corner.map(f64::from), size, f64::from(cell), wall)
    }

    /// Whether the light of a laser or camera stops at this collider: not at
    /// the robot itself, not at glass, and not at the fences around the
    /// floor, which are not there for sensors.
    fn stops_light(&self, handle: ColliderHandle, c: &Collider) -> bool {
        let seen = c.user_data != ROBOT && c.user_data != FENCE;
        seen && self.surfaces.get(&handle) != Some(&Surface::Glass)
    }

    /// Whether a laser or depth camera gets its light back from it.
    fn reflects(&self, handle: ColliderHandle) -> bool {
        self.surfaces.get(&handle) != Some(&Surface::Dark)
    }

    /// What the `which`th connected scanner measured in its last turn.
    fn scan(&mut self, lidar: &Lidar, which: usize) -> LaserScan {
        let scan_time = SCAN_EVERY as f32 / STEPS_PER_SECOND as f32;
        let (start, step) = fan(lidar);
        // As real drivers do, a turning scanner's scan is stamped with when
        // its first ray was measured, and says how long each ray took.
        let (mut ranges, stamp, time_increment) = if lidar.spinning {
            let first = self.steps + 1 - SCAN_EVERY;
            let stamp = first as f64 / STEPS_PER_SECOND as f64;
            let ranges = std::mem::take(&mut self.turned[which]);
            (ranges, stamp, scan_time / lidar.rays as f32)
        } else {
            (self.cast(lidar, 0..lidar.rays), self.time(), 0.0)
        };
        // A turn that began before the start lacks its first rays.
        ranges.resize(lidar.rays, f32::INFINITY);
        for r in ranges.iter_mut().filter(|r| r.is_finite()) {
            *r = (*r + self.noise.gauss() * lidar.noise as f32).max(0.0);
        }
        let frame = match which {
            0 => "laser".to_owned(),
            _ => format!("laser_{}", lidar.name),
        };
        LaserScan {
            header: Header::new(stamp, &frame),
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

    /// What the range sensors measure now: the nearest thing in each one's
    /// cone. Sound comes back from glass and dark things, light does not.
    fn ranges(&mut self) -> Vec<robo_msgs::Range> {
        let sensors: Vec<RangeSensor> = self.robot.ranges().to_vec();
        let now = self.time();
        let mut out = Vec::new();
        for (i, sensor) in sensors.iter().enumerate().filter(|(_, s)| s.connected) {
            let (fov, near, far) = sensor.reach();
            let light = sensor.kind.is_light();
            let (origin, rotation) = self.mount(sensor.on.as_deref(), sensor.position);
            let yaw = Rotation::from_rotation_z(sensor.yaw.to_radians() as f32);
            let tilt = Rotation::from_rotation_y(sensor.tilt.to_radians() as f32);
            let turn = rotation * yaw * tilt;
            // The floor counts only for a sensor that looks down at it.
            let floor = self.colors[0].0;
            let stops = |h: ColliderHandle, c: &Collider| {
                let floor_ok = h != floor || sensor.tilt > 0.0;
                let there = c.user_data != ROBOT && c.user_data != FENCE;
                floor_ok && there && (!light || self.stops_light(h, c))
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
                .filter(|d| *d >= near as f32)
                .fold(f32::INFINITY, f32::min);
            let spread = if light { 0.02 } else { 0.01 };
            let range = if nearest.is_finite() {
                (nearest * (1.0 + spread * self.noise.gauss())).max(near as f32)
            } else {
                f32::INFINITY
            };
            out.push(robo_msgs::Range {
                header: Header::new(now, &format!("range_{i}")),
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
        let floor = self.colors[0].0;
        self.world.contact_pairs().any(|p| {
            let mark = |h: ColliderHandle| self.world.colliders[h].user_data;
            let robot = |h| mark(h) == ROBOT;
            p.has_any_active_contact()
                && robot(p.collider1) != robot(p.collider2)
                && mark(p.collider1) != HELD
                && mark(p.collider2) != HELD
                && p.collider1 != floor
                && p.collider2 != floor
        })
    }

    /// Moves the legs. `step` does this by itself; call it after `mirror`.
    pub fn animate(&mut self, dt: f32) {
        let (body, _) = self.robot.base();
        if let Some(skin) = &mut self.skin {
            skin.animate(self.world.bodies[body].position(), dt);
        }
    }

    /// The physical shapes that are drawn as they are.
    fn plain(&self) -> &[(ColliderHandle, [f32; 3])] {
        let shown = if self.skin.is_some() {
            self.scenery
        } else {
            self.colors.len()
        };
        &self.colors[..shown]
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
        let mut out = Vec::new();
        for &(id, color) in self.plain() {
            let mut v = Visual {
                vertices: Vec::new(),
                triangles: Vec::new(),
                color,
            };
            let shape = self.world.colliders[id].shape();
            triangulate(shape, Pose::IDENTITY, &mut v.vertices, &mut v.triangles);
            out.push(v);
        }
        out.extend(self.skin.iter().flat_map(Skin::visuals));
        out.extend(self.arm_skin.iter().flat_map(Skin::visuals));
        out
    }

    /// The tool on an arm: which one, whether it is on, and where it is. Of
    /// an arm robot, or of the arm that a robot carries.
    pub fn tool(&self) -> Option<ToolView> {
        let arm = self.robot.arm()?;
        Some(arm.view(&self.world))
    }

    /// Where the tool point of the arm is now, in the world. z is up.
    pub fn tool_point(&self) -> Option<[f64; 3]> {
        let tool = self.robot.arm()?.tool(&self.world);
        Some(tool.translation.to_array().map(f64::from))
    }

    /// Where a link of the robot's arm is in the world now, z up: its
    /// position, and its rotation as x, y, z, w. "tool" is the tool point.
    /// None without an arm, or when the arm has no such link. Sensors with
    /// `on` sit there.
    pub fn link_place(&self, link: &str) -> Option<([f32; 3], [f32; 4])> {
        let at = self.robot.arm()?.frame(&self.world, link)?;
        Some((at.translation.to_array(), at.rotation.to_array()))
    }

    /// The names that a sensor's `on` may take: "tool" for the tool point,
    /// then the links of the robot's arm, in the URDF's order. Empty without
    /// an arm.
    pub fn mounts(&self) -> Vec<&str> {
        let Some(arm) = self.robot.arm() else {
            return Vec::new();
        };
        std::iter::once(TOOL).chain(arm.mounts()).collect()
    }

    /// The shapes of the tool on an arm, to draw at `ToolView::link`: none
    /// for a tool that has a model file of its own, or whose fingers are part
    /// of the arm's model. They change only when the tool does.
    pub fn tool_visuals(&self) -> Vec<Visual> {
        self.robot.arm().map_or(Vec::new(), ArmSim::tool_visuals)
    }

    /// The lines that an arm's pen or torch left on surfaces, as they are
    /// shown: they never move.
    pub fn drawn(&self) -> &[Stroke] {
        match self.robot.arm() {
            Some(arm) => arm.drawn(),
            None => &[],
        }
    }

    /// Position and rotation (x, y, z, w) of every visual, in the same order.
    /// z is up.
    pub fn poses(&self) -> Vec<([f32; 3], [f32; 4])> {
        let plain = self
            .plain()
            .iter()
            .map(|(id, _)| *self.world.colliders[*id].position());
        let bodies = &self.world.bodies;
        let skin = self.skin.as_ref().map_or(Vec::new(), |skin| {
            if let Robot::Arm(arm) = &self.robot {
                skin.place(&links(arm, bodies))
            } else {
                let (body, height) = self.robot.base();
                let sunk = match &self.robot {
                    Robot::Legged(r) => r.sunk(),
                    _ => 0.0,
                };
                skin.pose(bodies[body].position(), height, sunk)
            }
        });
        let arm = match (&self.arm_skin, self.robot.carried()) {
            (Some(skin), Some(arm)) => skin.place(&links(arm, bodies)),
            _ => Vec::new(),
        };
        plain
            .chain(skin)
            .chain(arm)
            .map(|p| (p.translation.to_array(), p.rotation.to_array()))
            .collect()
    }
}

/// Where each link of `arm` is now. Links without a body have nothing to
/// show.
fn links(arm: &ArmSim, bodies: &RigidBodySet) -> Vec<Pose> {
    (arm.links.iter())
        .map(|b| b.map_or(Pose::IDENTITY, |b| *bodies[b].position()))
        .collect()
}

/// Every sensor that sits on a link of the robot's arm names one that is
/// there: of the arm robot, or of the arm that a robot carries.
fn check_mounts(cfg: &RobotConfig, arm: Option<&ArmSim>) -> anyhow::Result<()> {
    check_on("camera", cfg.cameras(), arm)?;
    check_on("thermal camera", cfg.thermals(), arm)?;
    check_on("lidar", cfg.lidars(), arm)?;
    check_on("3D lidar", cfg.lidars_3d(), arm)?;
    check_on("range sensor", cfg.ranges(), arm)
}

/// Each of `all`, sensors of one kind, that sits on a link of `arm`.
fn check_on<T: Sensor>(kind: &str, all: &[T], arm: Option<&ArmSim>) -> anyhow::Result<()> {
    for s in all {
        let Some(link) = s.on() else { continue };
        let there = |a: &ArmSim| link == TOOL || a.mounts().any(|m| m == link);
        if !arm.is_some_and(there) {
            let links: Vec<&str> = arm.into_iter().flat_map(ArmSim::mounts).collect();
            anyhow::bail!(
                "the {kind} '{}' is on = \"{link}\", but the robot's arm has no link of that \
                 name. It has {}, and \"{TOOL}\" for the tool point.",
                s.name(),
                links.join(", ")
            );
        }
    }
    Ok(())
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
fn give_truth(brain: &mut dyn Brain, cfg: &RobotConfig, sim: &Simulation) -> anyhow::Result<bool> {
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

/// A simulation and a brain in one program, in lockstep.
pub struct Runner {
    pub sim: Simulation,
    pub brain: Box<dyn Brain>,
    /// Drives the robot with this velocity, instead of the brain.
    pub manual: Option<Twist>,
    /// What to do next, one after the other.
    pub goals: VecDeque<Step>,
    /// What it is doing, if that came from `goals`.
    pub goal: Option<Step>,
    /// The robot is to be picked up and put down elsewhere, once.
    pub carry: Option<Carry>,
    /// The brain is to be told where the robot was put.
    tell: bool,
    /// The brain is told where the robot really is, with every odometry, for
    /// `Localization::Perfect`.
    truth: bool,
    /// The words of `Step::Say`, for the app to speak. Test suites leave
    /// them.
    pub said: Vec<Words>,
    /// The cameras of each `Step::Photo`, for the app to take the pictures
    /// with. See `take_photos`.
    pub photos: Vec<Cameras>,
    /// Why a step failed, such as a `Step::Find` that found nothing. The
    /// steps after it are dropped.
    pub failed: Option<String>,
    /// What it does by itself now, rather than the brain.
    own: Option<Own>,
    /// What `Step::Find` looks with.
    camera: Camera,
}

/// A step that the runner does by itself, rather than the brain.
#[derive(Clone, Copy)]
enum Own {
    /// Until this simulated time.
    Wait(f64),
    /// Until a walking robot has sat down or stood up.
    Posture,
    /// Turns until the camera sees it, or until it has turned `turned`
    /// radians, a full circle, or `until`, a simulated time, has come.
    /// `yaw`: its heading when it looked last.
    Find {
        words: Words,
        turned: f64,
        yaw: f64,
        until: f64,
    },
}

/// How fast a robot turns while it looks for something, in rad/s.
const LOOK_TURN: f64 = 0.4;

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

/// The brain thinks at 20 Hz.
const THINK_EVERY: u64 = 12;

impl Runner {
    pub fn new(cfg: &RobotConfig, scene: &Scene) -> anyhow::Result<Self> {
        let mut brain = make_brain(cfg)?;
        brain.set_obstacles(&scene.obstacles(cfg)?);
        brain.set_keep_out(&scene.keep_out());
        let sim = Simulation::new(cfg, scene)?;
        let truth = give_truth(&mut *brain, cfg, &sim)?;
        Ok(Self {
            sim,
            brain,
            manual: None,
            goals: VecDeque::new(),
            goal: None,
            carry: None,
            tell: false,
            truth,
            said: Vec::new(),
            photos: Vec::new(),
            failed: None,
            own: None,
            camera: cfg.camera().0,
        })
    }

    /// Gives the robot a new brain made for `cfg`, such as after its
    /// `[navigation]` changed. The robot stays where it is, and the new brain
    /// starts without a map.
    pub fn renew_brain(&mut self, cfg: &RobotConfig, scene: &Scene) -> anyhow::Result<()> {
        let mut brain = make_brain(cfg)?;
        brain.set_obstacles(&scene.obstacles(cfg)?);
        brain.set_keep_out(&scene.keep_out());
        self.truth = give_truth(&mut *brain, cfg, &self.sim)?;
        self.brain = brain;
        self.goal = None;
        self.camera = cfg.camera().0;
        Ok(())
    }

    /// Gives the robot's arm the pose `name`, at joint angles `angles`, or
    /// puts it in the place of the pose with that name, such as one just
    /// saved in the robot's file: `Step::Pose` goes to it at once, without a
    /// new runner. Says why it cannot, such as for a robot without an arm.
    pub fn add_pose(&mut self, name: &str, angles: &[f64]) -> Result<(), String> {
        self.brain.add_pose(name, angles)
    }

    /// Drops the steps it has yet to do, and stops waiting or looking around.
    /// The brain goes on with its own goal.
    pub fn forget_steps(&mut self) {
        self.goals.clear();
        self.goal = None;
        self.own = None;
    }

    /// Whether it waits or looks around now, by itself rather than with the
    /// brain.
    pub fn busy(&self) -> bool {
        self.own.is_some()
    }

    /// Whether the step it took last from `goals` is done.
    pub fn done(&self) -> bool {
        match self.goal {
            None => false,
            Some(Step::Wait(_) | Step::Say(_) | Step::Find(_)) => self.own.is_none(),
            Some(Step::Sit | Step::Stand | Step::Photo(_)) => self.own.is_none(),
            Some(_) => self.brain.state() == State::Reached,
        }
    }

    /// The cameras of the `Step::Photo`s since this was last asked, for the
    /// app to take the pictures with.
    pub fn take_photos(&mut self) -> Vec<Cameras> {
        std::mem::take(&mut self.photos)
    }

    /// Begins to sit down or to stand up. Other robots go on at once.
    fn sit(&mut self, sit: bool) {
        if self.sim.set_sitting(sit) {
            self.own = Some(Own::Posture);
        }
    }

    /// Sends the arm to its pose with this name, or says why it cannot.
    fn pose(&mut self, name: Words) {
        if let Err(why) = self.brain.go_to_pose(name.as_str()) {
            // As the runner's own reasons are: from a small letter, without
            // a full stop.
            let why = why.trim_end_matches('.');
            let mut letters = why.chars();
            let first = letters.next().map(|c| c.to_ascii_lowercase());
            self.fail(first.into_iter().chain(letters).collect());
        }
    }

    /// Starts to look around for `words`, or says why it cannot.
    fn find(&mut self, words: Words) {
        if matches!(self.sim.robot, Robot::Arm(_)) {
            self.fail(format!("an arm cannot turn around to look for '{words}'"));
            return;
        }
        let now = self.sim.time();
        self.own = Some(Own::Find {
            words,
            turned: 0.0,
            yaw: self.sim.truth().pose.yaw(),
            // Three times as long as a full circle takes, for when something
            // holds it.
            until: now + 3.0 * std::f64::consts::TAU / LOOK_TURN,
        });
    }

    /// Ends the step it does, and drops the rest.
    fn fail(&mut self, why: String) {
        self.failed = Some(why);
        self.forget_steps();
    }

    /// Carries on with what it does by itself. Returns how to drive, when it
    /// drives rather than the brain.
    fn carry_on(&mut self, now: f64) -> Option<Twist> {
        match self.own? {
            Own::Wait(until) => {
                if now >= until {
                    self.own = None;
                }
                None
            }
            Own::Posture => {
                if self.sim.settled() {
                    self.own = None;
                }
                None
            }
            Own::Find {
                words,
                turned,
                yaw,
                until,
            } => {
                if self.sim.sees(&self.camera, words.as_str()) {
                    self.own = None;
                    return Some(Twist::default());
                }
                if turned >= std::f64::consts::TAU {
                    self.fail(format!("found no '{words}'"));
                    return Some(Twist::default());
                }
                if now >= until {
                    self.fail(format!("could not turn around to look for '{words}'"));
                    return Some(Twist::default());
                }
                let heading = self.sim.truth().pose.yaw();
                let by = heading - yaw;
                self.own = Some(Own::Find {
                    words,
                    turned: turned + by.sin().atan2(by.cos()).abs(),
                    yaw: heading,
                    until,
                });
                Some(Twist {
                    angular: [0.0, 0.0, LOOK_TURN],
                    ..Twist::default()
                })
            }
        }
    }

    pub fn step(&mut self) -> anyhow::Result<Option<Sensors>> {
        // An arm that it carries is lower while it sits.
        self.brain.set_drop(f64::from(self.sim.sunk()));
        // The robot must have seen something before it can plan.
        let ready = match self.goal {
            _ if self.own.is_some() => false,
            None => self.sim.steps >= u64::from(STEPS_PER_SECOND / 2),
            Some(_) => self.done(),
        };
        if ready && let Some(mut step) = self.goals.pop_front() {
            // A walking robot that sits stands up before it goes anywhere,
            // or turns to look around.
            let drives = match step {
                Step::Go(_) | Step::Find(_) => true,
                Step::Line(_) => self.sim.robot.arm().is_none(),
                _ => false,
            };
            if drives && self.sim.sitting() {
                self.goals.push_front(step);
                step = Step::Stand;
            }
            // Before it starts, which may fail at once.
            self.goal = Some(step);
            match step {
                Step::Go(pose) => self.brain.set_goal(pose),
                Step::Line(pose) => self.brain.set_line(pose),
                Step::Grip(close) => self.brain.grip(close),
                Step::UseTool(name) => self.brain.use_tool(name),
                Step::Wait(seconds) => self.own = Some(Own::Wait(self.sim.time() + seconds)),
                Step::Say(words) => self.said.push(words),
                Step::Find(words) => self.find(words),
                Step::Sit => self.sit(true),
                Step::Stand => self.sit(false),
                Step::Pose(name) => self.pose(name),
                Step::Photo(cameras) => self.photos.push(cameras),
            }
        }
        let mut sensors = self.sim.step();
        let now = self.sim.time();
        if let Some(carry) = self.carry.take_if(|c| now >= c.at) {
            self.carry_away(carry);
        }
        if (self.tell || self.truth)
            && let Some(s) = &mut sensors
            && let Some(odom) = &s.odom
        {
            // As RViz's 2D Pose Estimate tells a real robot's navigation. The
            // true position, every time.
            let header = odom.header.clone();
            let pose = self.sim.truth().pose;
            s.located = Some(robo_msgs::PoseStamped { header, pose });
            self.tell = false;
        }
        if let Some(s) = &sensors {
            self.brain.sense(s, now);
        }
        if self.sim.steps.is_multiple_of(THINK_EVERY) {
            let own = self.carry_on(now);
            let cmd = match self.manual.or(own) {
                Some(twist) => Some(Command::Velocity(twist)),
                None => self.brain.think(now),
            };
            if let Some(cmd) = cmd {
                // Driven while it sits, such as by hand, it stands up first.
                let walks = matches!(&cmd, Command::Velocity(t) if *t != Twist::default());
                if walks && self.own.is_none() && self.sim.sitting() {
                    self.sim.set_sitting(false);
                }
                self.sim.command(&cmd)?;
            }
        }
        Ok(sensors)
    }

    /// Picks the robot up now and puts it down up to `far` metres away, where
    /// there is room for it in `scene`. Its odometry does not notice.
    pub fn carry_now(&mut self, scene: &Scene, far: f32) {
        let carry = Carry {
            at: self.sim.time(),
            far,
            scene: scene.clone(),
            random: Noise::new(self.sim.steps),
        };
        self.carry_away(carry);
    }

    /// Picks the robot up and puts it down at `at`, facing `yaw`, if there is
    /// room for it there. Its odometry does not notice. With `tell`, the brain
    /// is told where it stands; without, it has to find itself. Returns
    /// whether there was room.
    pub fn put(&mut self, at: [f32; 2], yaw: f32, tell: bool) -> bool {
        if !self.sim.has_room(at, self.sim.radius + 0.05, false) {
            return false;
        }
        let pose = self.sim.truth().pose;
        let from = pose.position.map(|v| v as f32);
        let turn = yaw - pose.yaw() as f32;
        self.sim.carry([at[0] - from[0], at[1] - from[1]], turn);
        self.tell = tell;
        true
    }

    /// Puts the robot down where there is room for it.
    fn carry_away(&mut self, carry: Carry) {
        let Carry {
            far,
            scene,
            mut random,
            ..
        } = carry;
        let at = self.sim.truth().pose.position.map(|v| v as f32);
        let from = [at[0], at[1]];
        let size = self.sim.radius + 0.1;
        let free = |p| self.sim.has_room(p, size, false);
        let to = scene.nearby(from, size, far, free, &mut random);
        let turn = PI * (2.0 * random.uniform() - 1.0);
        self.sim.carry([to[0] - from[0], to[1] - from[1]], turn);
    }

    /// Runs until the goal is reached or `timeout` simulated seconds have
    /// passed. Returns the brain's final state and whether anything was hit.
    pub fn run_to(&mut self, goal: robo_msgs::Pose, timeout: f64) -> anyhow::Result<(State, bool)> {
        // Let the robot settle and look around first.
        for _ in 0..STEPS_PER_SECOND / 2 {
            self.step()?;
        }
        self.brain.set_goal(goal);
        let end = self.sim.time() + timeout;
        let mut hit = false;
        while self.sim.time() < end {
            self.step()?;
            hit |= self.sim.robot_touches_obstacle();
            if self.brain.state() == State::Reached {
                break;
            }
        }
        Ok((self.brain.state(), hit))
    }
}
