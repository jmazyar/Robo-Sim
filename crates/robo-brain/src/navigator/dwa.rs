//! The dynamic window approach: tries the speeds that the robot can reach in
//! the next moment, imagines where each would take it, and picks the one that
//! heads best for the path, keeps clear of what it sees, and is fast. Braking
//! is always allowed at once, and no choice is faster than the robot could
//! still stop from, as `speed_limit` says.

use super::{Motion, Navigator, wrap};
use nalgebra::{Isometry2, Point2, Rotation2, Vector2};
use robo_msgs::Twist;
use std::f64::consts::PI;

/// How far ahead each choice is imagined, in seconds, and in steps of that.
const HORIZON: f64 = 1.5;
const STEP: f64 = 0.1;
/// Choices along each axis of speed.
const SAMPLES: usize = 7;
/// The directions that robots which move sideways try.
const DIRECTIONS: usize = 16;
/// How much heading, clearance and speed count.
const WEIGHTS: [f64; 3] = [1.0, 0.4, 0.3];
/// Farther than this from everything counts as fully clear, in metres.
const CLEAR: f64 = 1.0;
/// How fast the turn rate may change: this many times the largest turn rate,
/// per second.
const TURN_ACCEL: f64 = 4.0;

/// One choice of speed, in the robot's frame: the velocity and the turn rate.
struct Choice {
    velocity: Vector2<f64>,
    turn: f64,
}

/// What every choice is judged by, worked out once per moment.
struct View<'a> {
    /// What the sensors see, as `seen` gives it.
    seen: &'a [Vector2<f64>],
    /// Of those, what any choice could come near. The rest are farther than
    /// `CLEAR` beyond `inner` from every point of every way, so the
    /// clearance, which counts up to `CLEAR`, is the same without them.
    near: Vec<Vector2<f64>>,
    /// The narrowest part of the robot.
    inner: f64,
    /// Whether it can turn left, and right, as `can_turn` says.
    turns: [bool; 2],
}

impl Navigator {
    /// The command for the next moment, by DWA. `aim` is the point on the
    /// path to head for, in the robot's frame, and `speed` the most that the
    /// path allows now, both as `decide` works them out. `here` is where the
    /// robot is on the map.
    pub(super) fn dwa(
        &mut self,
        seen: Option<&[Vector2<f64>]>,
        aim: Vector2<f64>,
        speed: f64,
        dt: f64,
        here: Isometry2<f64>,
        mut out: Twist,
    ) -> Twist {
        let curve = self.motion == Motion::Differential;
        // The point on the path is near. Farther along the same way, choices
        // that are fast do not pass it, unless the goal is near.
        let at = here.translation.vector;
        let goal = match self.goal {
            Some(g) => Vector2::new(g.position[0], g.position[1]),
            None => at,
        };
        let remaining = (goal - at).norm();
        let far = aim.norm().max((HORIZON * speed).min(remaining));
        let aim = aim.try_normalize(1e-9).map_or(aim, |dir| dir * far);
        let choices = self.choices(speed, dt, aim);
        let ways: Vec<_> = choices.iter().map(|c| imagine(c, curve)).collect();
        let view = seen.map(|seen| self.view(seen, &ways));
        let mut best: Option<(usize, f64)> = None;
        for (i, (c, way)) in choices.iter().zip(&ways).enumerate() {
            if let Some(score) = self.score(c, way, view.as_ref(), aim)
                && best.is_none_or(|(_, b)| score > b)
            {
                best = Some((i, score));
            }
        }
        if let Some(workings) = &mut self.workings {
            let on_map = |way: &Vec<Vector2<f64>>| -> Vec<[f64; 2]> {
                (way.iter())
                    .map(|p| {
                        let p = here * Point2::from(*p);
                        [p.x, p.y]
                    })
                    .collect()
            };
            workings.trajectories = ways.iter().map(on_map).collect();
            workings.chosen = best.map(|(i, _)| i);
        }
        // Nothing is safe: it stands still.
        let (velocity, turn) = match best {
            Some((i, _)) => (choices[i].velocity, choices[i].turn),
            None => (Vector2::zeros(), 0.0),
        };
        self.velocity = velocity;
        out.linear[0] = velocity.x;
        out.linear[1] = velocity.y;
        out.angular[2] = turn;
        out
    }

    /// The speeds that it can reach in the next `dt` seconds, up to `speed`.
    fn choices(&self, speed: f64, dt: f64, aim: Vector2<f64>) -> Vec<Choice> {
        let top = speed.min(self.max_speed);
        let reach = self.max_accel * dt;
        let steps = |low: f64, high: f64| {
            (0..SAMPLES).map(move |i| low + (high - low) * i as f64 / (SAMPLES - 1) as f64)
        };
        let mut out = Vec::new();
        if self.motion == Motion::Differential {
            let turning = self.odoms.back().map_or(0.0, |o| o.twist.angular[2]);
            let spin = TURN_ACCEL * self.max_turn * dt;
            let (low, high) = (turning - spin, turning + spin);
            // Braking is always allowed at once.
            let fastest = top.min(self.velocity.x.max(0.0) + reach);
            for v in steps(0.0, fastest) {
                // A car turns only as it moves, and no tighter than it can.
                let most = match self.min_radius > 0.0 {
                    true => self.max_turn.min(v / self.min_radius),
                    false => self.max_turn,
                };
                for w in steps(low, high) {
                    out.push(Choice {
                        velocity: Vector2::new(v, 0.0),
                        turn: w.clamp(-most, most),
                    });
                }
            }
            return out;
        }
        // Robots that move sideways turn as `decide` has them: those that
        // walk sideways slowly, and drones, face where they go.
        let ahead = self.max_sideways < self.max_speed || self.motion == Motion::Flying;
        let facing = aim.y.atan2(aim.x);
        let turn = if ahead && self.can_turn(facing) {
            (1.5 * facing).clamp(-self.max_turn, self.max_turn)
        } else {
            0.0
        };
        out.push(Choice {
            velocity: Vector2::zeros(),
            turn,
        });
        for k in 0..DIRECTIONS {
            let a = 2.0 * PI * k as f64 / DIRECTIONS as f64;
            let dir = Vector2::new(a.cos(), a.sin());
            // As fast as it goes that way now, and a little faster.
            let fastest = top.min(self.velocity.dot(&dir).max(0.0) + reach);
            // Slower sideways, if it must be.
            let fastest = fastest.min(self.max_sideways / dir.y.abs().max(1e-9));
            for v in steps(0.0, fastest).skip(1) {
                out.push(Choice {
                    velocity: dir * v,
                    turn,
                });
            }
        }
        out
    }

    /// What the choices, which take the robot along `ways`, are judged by,
    /// with `seen` from `seen`.
    fn view<'a>(&self, seen: &'a [Vector2<f64>], ways: &[Vec<Vector2<f64>>]) -> View<'a> {
        // The narrowest part of the robot: braking takes care of what is
        // ahead, this of what it would pass.
        let inner = self.half.map_or(self.radius, |[l, w]| l.min(w));
        // No way goes farther from the robot than `reach`. Past `far`, all
        // is farther than `CLEAR` beyond `inner` from every way, with room
        // for rounding.
        let reach = ways.iter().flatten().map(|p| p.norm()).fold(0.0, f64::max);
        let far = reach + CLEAR + inner + 0.01;
        // Only the sign of the turn counts.
        let turns = if self.motion == Motion::Differential {
            [self.can_turn(1.0), self.can_turn(-1.0)]
        } else {
            [true; 2]
        };
        View {
            seen,
            near: seen.iter().filter(|s| s.norm() <= far).copied().collect(),
            inner,
            turns,
        }
    }

    /// How good a choice is, or None if it is not safe. `way` is where it
    /// would take the robot, in its frame.
    fn score(
        &self,
        c: &Choice,
        way: &[Vector2<f64>],
        view: Option<&View<'_>>,
        aim: Vector2<f64>,
    ) -> Option<f64> {
        let view = view?;
        let speed = c.velocity.norm();
        if let Some(dir) = c.velocity.try_normalize(1e-6)
            && speed > self.speed_limit(Some(view.seen), dir) + 1e-9
        {
            return None;
        }
        let curve = self.motion == Motion::Differential;
        if curve && c.turn.abs() > 1e-6 && !view.turns[usize::from(c.turn < 0.0)] {
            return None;
        }
        let clearance = if speed < 1e-6 {
            CLEAR
        } else {
            // The root of the least square is the least distance.
            let nearest = |p: &Vector2<f64>| {
                (view.near.iter())
                    .map(|s| (p - s).norm_squared())
                    .fold(f64::INFINITY, f64::min)
            };
            let least = way[1..].iter().map(nearest).fold(f64::INFINITY, f64::min);
            least.sqrt() - view.inner
        };
        if clearance <= 0.0 {
            return None;
        }
        let end = *way.last()?;
        let heading = if curve {
            let to_aim = aim - end;
            if to_aim.norm() < 0.05 {
                1.0
            } else {
                1.0 - wrap(to_aim.y.atan2(to_aim.x) - c.turn * HORIZON).abs() / PI
            }
        } else {
            match c.velocity.try_normalize(1e-6) {
                Some(dir) => 1.0 - dir.angle(&aim) / PI,
                None => 0.0,
            }
        };
        let [h, k, s] = WEIGHTS;
        Some(h * heading + k * clearance.min(CLEAR) / CLEAR + s * speed / self.max_speed)
    }
}

/// Where a choice takes the robot, in its frame: one point every `STEP`.
/// Only robots that must point where they drive curve.
fn imagine(c: &Choice, curve: bool) -> Vec<Vector2<f64>> {
    let mut at = Vector2::zeros();
    let mut yaw = 0.0;
    let mut way = vec![at];
    for _ in 0..(HORIZON / STEP).round() as usize {
        if curve {
            yaw += c.turn * STEP;
        }
        at += Rotation2::new(yaw) * c.velocity * STEP;
        way.push(at);
    }
    way
}
