//! The picture of a camera on the arm, such as one on its wrist, under the
//! views of the arm. A click in it moves the tool to what it shows there: as
//! far as a depth camera measures, or for a camera that sees only colours,
//! where that pixel's line of sight meets the floor.

use crate::real::PictureView;
use crate::sensors::Moment;
use crate::session::Session;
use bevy::math::{Quat, Vec3};
use bevy_egui::egui;
use egui::{Color32, Pos2, Rect, Sense, Vec2};
use robo_link::Picture;
use robo_msgs::{Camera, Pose, first_connected};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// How often a simulated camera takes its picture again, at most.
const EVERY: Duration = Duration::from_millis(250);
/// How wide the picture shows, in points, and how high at most.
const WIDE: f32 = 240.0;
const HIGH: f32 = 240.0;
/// How far above what it points at the tool stops, in metres, so as not to
/// push into it.
const LIFT: f32 = 0.02;

const ABOUT: &str = "Click in the picture to move the tool to what it shows there. Hold Shift \
                     as you click to add the move as the next step instead.";
const REAL_ABOUT: &str = "Click in the picture to set where the tool is to go: the real arm \
                          moves only when you press Move.";
const FLOOR: &str = "This camera sees only colours: a click finds the floor there, not what \
                     stands on it.";
const NO_DISTANCES: &str = "Its distances do not come here: a click finds the floor there, not \
                            what stands on it.";
const WAITING: &str = "Waiting for the camera's pictures.";
const UNPLACED: &str = "Where the camera is is not known.";
const UNMEASURED: &str = "The camera measures nothing there: click on something nearer.";
const ABOVE_FLOOR: &str = "That is not on the floor: click lower in the picture.";
const OUTSIDE: &str = "That is outside what the lens sees.";

/// Where a camera was when it took a picture, in the world, z up.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Eye {
    at: Vec3,
    /// How it is turned: x ahead of it, y to its left, z up.
    turn: Quat,
    /// Half its field of view across, in radians.
    half: f32,
    fisheye: bool,
}

/// Where the arm's base is in the world: tool goals are from it.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Base {
    at: Vec3,
    turn: Quat,
}

/// A picture, with where the camera and the arm's base were.
struct Shot {
    picture: Arc<Picture>,
    /// A real depth camera's distances, which come apart from its colours.
    depth: Option<Arc<Picture>>,
    eye: Eye,
    base: Base,
    /// The camera measures how far each pixel is.
    measures: bool,
}

impl Shot {
    /// How far each pixel is, in metres: empty when that is not known.
    fn metres(&self) -> &[f32] {
        let fits = |p: &Picture| {
            let same = [p.width, p.height] == [self.picture.width, self.picture.height];
            same && p.metres.len() == p.width * p.height
        };
        if fits(&self.picture) {
            return &self.picture.metres;
        }
        match &self.depth {
            Some(depth) if fits(depth) => &depth.metres,
            _ => &[],
        }
    }
}

/// The picture of a camera on the arm, and what a click in it does.
#[derive(Default)]
pub(super) struct ArmCamera {
    /// How the links of the arm that it is for go: see `update`.
    prefix: String,
    /// The names of the cameras on the arm, and which one shows.
    names: Vec<String>,
    chosen: usize,
    shot: Option<Shot>,
    texture: PictureView,
    /// When a simulated picture was taken, and of what moment: while that
    /// stays the same, so does the picture.
    made: Option<(Instant, Moment)>,
    /// Why there is no picture.
    problem: Option<String>,
    /// Why the last click moved nothing.
    note: Option<&'static str>,
}

impl ArmCamera {
    /// Takes the picture of the chosen camera on the arm whose links go by
    /// `prefix`: "" for the robot's first arm, or such as "left/" for the
    /// arm called "left". `tool`: where its tool is now, from its base.
    pub(super) fn update(&mut self, session: &Session, prefix: &str, tool: &Pose) {
        let cfg = &session.cfg;
        // Most robots have no camera on an arm.
        if cfg.cameras().iter().all(|c| c.on.is_none()) {
            self.names.clear();
            self.forget();
            return;
        }
        let mounts = session.sim().mounts_of(session.chosen());
        let arms: Vec<&str> = cfg.more_arms().iter().map(|a| a.name.as_str()).collect();
        let on = |c: &&Camera| {
            let link = c.on.as_deref();
            c.connected && link.is_some_and(|l| on_arm(l, prefix, &mounts, &arms))
        };
        let cameras: Vec<&Camera> = cfg.cameras().iter().filter(on).collect();
        let names = cameras.iter().copied().map(name);
        if self.prefix != prefix || !names.eq(self.names.iter().map(String::as_str)) {
            self.prefix = prefix.to_owned();
            self.names = cameras.iter().map(|c| name(c).to_owned()).collect();
            self.chosen = 0;
            self.forget();
        }
        let Some(camera) = cameras.get(self.chosen).copied() else {
            self.forget();
            return;
        };
        let real = session.real_robot().filter(|_| !session.is_practice());
        let (picture, depth, eye, base) = match real {
            Some(robot) => {
                // The first camera's pictures come as from a robot with one.
                let lead = first_connected(cfg.cameras());
                let first = lead.is_some_and(|c| std::ptr::eq(c, camera));
                let arrived = if first {
                    robot.picture.as_ref()
                } else {
                    robot.pictures.get(&camera.name)
                };
                let picture = match arrived {
                    Some(Ok(picture)) => picture.clone(),
                    Some(Err(why)) => return self.cannot(why),
                    None => return self.cannot(WAITING),
                };
                let same = |s: &Shot| Arc::ptr_eq(&s.picture, &picture);
                if self.shot.as_ref().is_some_and(same) {
                    return;
                }
                let Some((eye, base)) = place(session, camera, prefix, tool) else {
                    return self.cannot(UNPLACED);
                };
                let depth = robot.depth.as_ref().and_then(|d| d.as_ref().ok());
                let depth = depth.filter(|_| first && camera.depth).cloned();
                (picture, depth, eye, base)
            }
            None => {
                let moment = Moment::of(session);
                let fresh = |(at, of): &(Instant, Moment)| at.elapsed() < EVERY || *of == moment;
                if self.shot.is_some() && self.made.as_ref().is_some_and(fresh) {
                    return;
                }
                let Some((eye, base)) = place(session, camera, prefix, tool) else {
                    return self.cannot(UNPLACED);
                };
                let look = session.look(camera);
                self.made = Some((Instant::now(), moment));
                let picture = Picture {
                    width: look.width,
                    height: look.height,
                    rgba: look.rgba,
                    metres: look.depth,
                };
                (Arc::new(picture), None, eye, base)
            }
        };
        self.problem = None;
        self.shot = Some(Shot {
            picture,
            depth,
            eye,
            base,
            measures: camera.depth,
        });
    }

    /// There is no picture, for this reason.
    fn cannot(&mut self, why: &str) {
        self.shot = None;
        if self.problem.as_deref() != Some(why) {
            self.problem = Some(why.to_owned());
        }
    }

    /// Forgets the picture, as for another camera.
    fn forget(&mut self) {
        self.shot = None;
        self.made = None;
        self.problem = None;
        self.note = None;
    }

    /// The picture, and a chooser of the camera if the arm has several. A
    /// click gives where the tool is to go, from the arm's base, and whether
    /// with Shift, as the next step. `hold`: a real arm, which waits for
    /// Move.
    pub(super) fn ui(&mut self, ui: &mut egui::Ui, hold: bool) -> Option<([f64; 3], bool)> {
        if self.names.is_empty() {
            return None;
        }
        ui.horizontal(|ui| {
            ui.label("Camera:");
            if self.names.len() == 1 {
                ui.label(self.names[0].as_str());
                return;
            }
            let was = self.chosen;
            let shown = self.names.get(was).map_or("", String::as_str);
            egui::ComboBox::from_id_salt("arm camera")
                .selected_text(shown)
                .show_ui(ui, |ui| {
                    for (k, name) in self.names.iter().enumerate() {
                        ui.selectable_value(&mut self.chosen, k, name.as_str());
                    }
                });
            if self.chosen != was {
                self.forget();
            }
        });
        let Some(shot) = &self.shot else {
            ui.weak(self.problem.as_deref().unwrap_or(WAITING));
            return None;
        };
        let size = [shot.picture.width, shot.picture.height];
        if size.contains(&0) {
            return None;
        }
        let high = (WIDE * size[1] as f32 / size[0] as f32).min(HIGH);
        let (response, painter) = ui.allocate_painter(Vec2::new(WIDE, high), Sense::click());
        let texture = self.texture.show(ui.ctx(), "arm camera", &shot.picture);
        let whole = Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0));
        painter.image(texture.id(), response.rect, whole, Color32::WHITE);
        let mut goal = None;
        if response.clicked()
            && let Some(at) = response.interact_pointer_pos()
        {
            let spot = (at - response.rect.min) / response.rect.size();
            let metres = shot.metres();
            match seen_at(&shot.eye, &shot.base, size, metres, [spot.x, spot.y]) {
                Ok(at) => {
                    self.note = None;
                    let later = ui.input(|i| i.modifiers.shift);
                    goal = Some((at, later));
                }
                Err(why) => self.note = Some(why),
            }
        }
        response.on_hover_text(if hold { REAL_ABOUT } else { ABOUT });
        if shot.metres().is_empty() {
            let why = if shot.measures { NO_DISTANCES } else { FLOOR };
            ui.weak(why);
        }
        if let Some(note) = self.note {
            ui.colored_label(ui.visuals().warn_fg_color, note);
        }
        goal
    }
}

/// What a camera is called: "camera" for one that goes without a name.
fn name(camera: &Camera) -> &str {
    match camera.name.as_str() {
        "" => "camera",
        called => called,
    }
}

/// Whether a sensor `on` a link of the robot sits on the arm whose links go
/// by `prefix`: "" for the first arm, or such as "left/". `mounts` are the
/// links of all the robot's arms that sensors can sit on, and `arms` the
/// names of the arms beside the first.
fn on_arm(on: &str, prefix: &str, mounts: &[&str], arms: &[&str]) -> bool {
    let theirs = |arm: &&str| on.strip_prefix(*arm).is_some_and(|l| l.starts_with('/'));
    if !mounts.contains(&on) {
        return false;
    }
    if prefix.is_empty() {
        !arms.iter().any(theirs)
    } else {
        on.starts_with(prefix)
    }
}

/// Where `camera`, on a link of the arm, is now, and how it looks, as the
/// simulation places it.
fn eye_of(session: &Session, camera: &Camera) -> Option<Eye> {
    let (at, turn) = session.link_place(camera.on.as_deref()?)?;
    let (at, turn) = (Vec3::from_array(at), Quat::from_array(turn));
    let place = Vec3::from_array(camera.position.map(|v| v as f32));
    let yaw = Quat::from_rotation_z(camera.yaw.to_radians() as f32);
    let tilt = Quat::from_rotation_y(camera.tilt.to_radians() as f32);
    Some(Eye {
        at: at + turn * place,
        turn: turn * yaw * tilt,
        half: camera.fov.to_radians() as f32 / 2.0,
        fisheye: camera.fisheye,
    })
}

/// Where `camera`, on a link of the arm whose links go by `prefix`, and the
/// arm's base are now, the tool being at `tool` from the base.
fn place(session: &Session, camera: &Camera, prefix: &str, tool: &Pose) -> Option<(Eye, Base)> {
    let (at, turn) = session.link_place(&format!("{prefix}tool"))?;
    let base = base_from(Vec3::from_array(at), Quat::from_array(turn), tool);
    Some((eye_of(session, camera)?, base))
}

/// Where the arm's base is in the world, from where its tool is: `at`, and
/// turned by `turn`, in the world, and `tool` from the base.
fn base_from(at: Vec3, turn: Quat, tool: &Pose) -> Base {
    let own = Quat::from_array(tool.orientation.map(|v| v as f32));
    let base = turn * own.normalize().inverse();
    let from_base = Vec3::from_array(tool.position.map(|v| v as f32));
    Base {
        at: at - base * from_base,
        turn: base,
    }
}

/// The pixel at `spot`, from 0 to 1 across and down a picture `size` pixels
/// wide and high: across, then down.
fn pixel(size: [usize; 2], spot: [f32; 2]) -> [usize; 2] {
    let at = |k: usize| {
        let most = size[k].saturating_sub(1);
        ((spot[k] * size[k] as f32).max(0.0) as usize).min(most)
    };
    [at(0), at(1)]
}

/// Which way the pixel at `spot` looks from the camera, x ahead, y left and
/// z up, of unit length, as the simulation's cameras see: from its middle.
/// None outside a fisheye's circle.
fn ray(eye: &Eye, size: [usize; 2], spot: [f32; 2]) -> Option<Vec3> {
    let [u, v] = pixel(size, spot).map(|p| p as f32 + 0.5);
    let (half_w, half_h) = (size[0] as f32 / 2.0, size[1] as f32 / 2.0);
    let (left, up) = (half_w - u, half_h - v);
    if !eye.fisheye {
        let focal = half_w / eye.half.tan();
        return Some(Vec3::new(focal, left, up).normalize());
    }
    let focal = half_w / eye.half;
    let out = left.hypot(up);
    let angle = out / focal;
    if angle > eye.half {
        return None;
    }
    let (sin, cos) = angle.sin_cos();
    let k = if out > 0.0 { sin / out } else { 0.0 };
    Some(Vec3::new(cos, left * k, up * k))
}

/// Where the tool is to go for a click at `spot`, from 0 to 1 across and
/// down a picture `size` pixels wide and high: a little above what the
/// pixel shows, from the arm's base. With `metres`, how far each pixel is
/// along the camera's axis, as far as that; else where the pixel's line of
/// sight meets the floor. Or why it cannot.
fn seen_at(
    eye: &Eye,
    base: &Base,
    size: [usize; 2],
    metres: &[f32],
    spot: [f32; 2],
) -> Result<[f64; 3], &'static str> {
    let along = ray(eye, size, spot).ok_or(OUTSIDE)?;
    let way = eye.turn * along;
    let point = if metres.is_empty() {
        if way.z > -1e-3 {
            return Err(ABOVE_FLOOR);
        }
        eye.at + way * (-eye.at.z / way.z)
    } else {
        let [u, v] = pixel(size, spot);
        let d = metres.get(v * size[0] + u).copied().unwrap_or(0.0);
        if d.is_nan() || d <= 0.0 {
            return Err(UNMEASURED);
        }
        // A fisheye measures how far, others how far ahead.
        let distance = if eye.fisheye { d } else { d / along.x };
        eye.at + way * distance
    };
    let lifted = point + Vec3::Z * LIFT;
    let from_base = base.turn.inverse() * (lifted - base.at);
    Ok(from_base.to_array().map(f64::from))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-3)
    }

    /// A camera 1 m above the floor that looks straight down, 90° wide.
    fn down() -> Eye {
        Eye {
            at: Vec3::new(0.5, 0.0, 1.0),
            turn: Quat::from_rotation_y(std::f32::consts::FRAC_PI_2),
            half: std::f32::consts::FRAC_PI_4,
            fisheye: false,
        }
    }

    const AT_ORIGIN: Base = Base {
        at: Vec3::ZERO,
        turn: Quat::IDENTITY,
    };

    #[test]
    fn a_pixel_is_found_from_where_it_is_clicked() {
        assert_eq!(pixel([160, 120], [0.0, 0.0]), [0, 0]);
        assert_eq!(pixel([160, 120], [0.5, 0.5]), [80, 60]);
        assert_eq!(pixel([160, 120], [1.0, 1.0]), [159, 119]);
        assert_eq!(pixel([160, 120], [-0.2, 1.5]), [0, 119]);
    }

    #[test]
    fn a_click_finds_the_floor_or_what_is_measured() {
        let eye = down();
        // A picture of 2 by 2 pixels: each looks a little to the side.
        let size = [2, 2];
        let floor = seen_at(&eye, &AT_ORIGIN, size, &[], [0.5, 0.5]);
        let floor = floor.expect("on the floor");
        assert!(floor[2] > 0.0 && floor[2] < 0.03, "{floor:?}");
        // The top left pixel looks ahead and to the left: down is ahead.
        let left = seen_at(&eye, &AT_ORIGIN, size, &[], [0.1, 0.1]);
        let left = left.expect("on the floor");
        assert!(left[0] > 0.5 && left[1] > 0.0, "{left:?}");
        // Measured 0.6 m ahead: 0.4 m above the floor.
        let metres = [0.6; 4];
        let near = seen_at(&eye, &AT_ORIGIN, size, &metres, [0.9, 0.9]);
        let near = near.expect("measured");
        assert!((near[2] - 0.42).abs() < 1e-3, "{near:?}");
        let none = seen_at(&eye, &AT_ORIGIN, size, &[0.0; 4], [0.5, 0.5]);
        assert_eq!(none, Err(UNMEASURED));
        // One that looks ahead sees no floor in its top half.
        let ahead = Eye {
            turn: Quat::IDENTITY,
            ..eye
        };
        let sky = seen_at(&ahead, &AT_ORIGIN, size, &[], [0.5, 0.2]);
        assert_eq!(sky, Err(ABOVE_FLOOR));
    }

    #[test]
    fn the_middle_pixel_looks_straight_ahead() {
        let eye = down();
        let way = ray(&eye, [3, 3], [0.5, 0.5]).expect("a ray");
        assert!((way - Vec3::X).length() < 1e-6);
        let fisheye = Eye {
            fisheye: true,
            ..eye
        };
        let way = ray(&fisheye, [3, 3], [0.5, 0.5]).expect("a ray");
        assert!((way - Vec3::X).length() < 1e-6);
        // The corner of a narrow fisheye is outside its circle.
        let narrow = Eye {
            half: 0.1,
            ..fisheye
        };
        assert_eq!(ray(&narrow, [100, 100], [0.0, 0.0]), None);
    }

    #[test]
    fn goals_are_from_the_arms_base() {
        // A base 1 m ahead and 2 m to the left, turned a quarter to the left.
        let turn = Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
        let base = Base {
            at: Vec3::new(1.0, 2.0, 0.3),
            turn,
        };
        // Its tool 0.4 m ahead of it, pointing down.
        let tool = Pose {
            position: [0.4, 0.0, 0.2],
            orientation: [0.0, 1.0, 0.0, 0.0],
        };
        let own = Quat::from_array([0.0, 1.0, 0.0, 0.0]);
        let world = base.at + turn * Vec3::new(0.4, 0.0, 0.2);
        let found = base_from(world, turn * own, &tool);
        assert!((found.at - base.at).length() < 1e-5);
        assert!(found.turn.dot(turn).abs() > 1.0 - 1e-6);
        // Straight down from 1 m above the floor, at x 1, y 2.4 in the
        // world: 0.4 m ahead of the base, 0.3 m below it.
        let eye = Eye {
            at: Vec3::new(1.0, 2.4, 1.0),
            ..down()
        };
        let at = seen_at(&eye, &found, [1, 1], &[], [0.5, 0.5]);
        let at = at.expect("on the floor");
        assert!(close(at, [0.4, 0.0, -0.28]), "{at:?}");
    }

    #[test]
    fn cameras_belong_to_the_arm_they_sit_on() {
        let mounts = ["tool", "Link6", "left/tool", "left/Link6"];
        let arms = ["left"];
        assert!(on_arm("tool", "", &mounts, &arms));
        assert!(on_arm("Link6", "", &mounts, &arms));
        assert!(!on_arm("left/Link6", "", &mounts, &arms));
        assert!(on_arm("left/Link6", "left/", &mounts, &arms));
        assert!(!on_arm("Link6", "left/", &mounts, &arms));
        // A pan-tilt head is not on an arm.
        assert!(!on_arm("head", "", &mounts, &arms));
    }
}
