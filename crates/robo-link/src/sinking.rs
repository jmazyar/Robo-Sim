//! How far a walking robot's body is below where it is when it stands, such
//! as while it sits. An arm that it carries is that much lower too, so its
//! goals in the world are worked out from there (`Brain::set_drop`).

/// Follows how far a walking robot's body went down. A robot that reports
/// the height of its body, such as a Unitree Go2, is measured: by how much
/// lower its body is than when it last stood. Others go down by how far
/// their robot file says they sit, evenly over the time that sitting down
/// takes, and up again the same way, as in the simulation.
#[derive(Clone, Debug, Default)]
pub struct Sinking {
    /// How far its body goes down when it sits, in metres.
    full: f64,
    /// How fast it goes down and up again when it is not measured, in m/s.
    speed: f64,
    /// How far it is down now, in metres.
    now: f64,
    /// The height of its body when it last stood still on its feet, as it
    /// reported.
    standing: Option<f64>,
    /// When it was last followed, in seconds.
    at: Option<f64>,
}

impl Sinking {
    /// For a robot whose body goes `full` metres down when it sits, which
    /// takes `seconds`. It stands at first.
    pub fn new(full: f64, seconds: f64) -> Self {
        let mut sinking = Self::default();
        sinking.sit_by(full, seconds);
        sinking
    }

    /// From now on, its body goes `full` metres down when it sits, which
    /// takes `seconds`, such as for a robot file that changed. How far it is
    /// down now stays.
    pub fn sit_by(&mut self, full: f64, seconds: f64) {
        self.full = full.max(0.0);
        self.speed = self.full / seconds.max(0.01);
    }

    /// How far its body is down now, in metres, at `now` seconds on any
    /// clock. `sits`: whether it sits or is sitting down. `settled`: whether
    /// it is done sitting down or standing up. `height`: the height of its
    /// body above the floor, if the robot reports it.
    pub fn follow(&mut self, sits: bool, settled: bool, height: Option<f64>, now: f64) -> f64 {
        let waited = self.at.map_or(0.0, |at| (now - at).max(0.0));
        self.at = Some(now);
        let height = height.filter(|h| h.is_finite());
        if let Some(h) = height
            && !sits
            && settled
        {
            self.standing = Some(h);
        }
        if let (Some(h), Some(standing)) = (height, self.standing) {
            self.now = (standing - h).max(0.0);
            return self.now;
        }
        let goal = if sits { self.full } else { 0.0 };
        let step = self.speed * waited;
        // Stops at the goal exactly, not a rounding error before it.
        self.now = if (goal - self.now).abs() <= step {
            goal
        } else if goal > self.now {
            self.now + step
        } else {
            self.now - step
        };
        self.now
    }
}
