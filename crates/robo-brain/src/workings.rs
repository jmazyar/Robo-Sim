//! What the chosen methods of navigation tried, to draw it.

/// What the brain's methods tried last, so that a window can show how they
/// work. Kept only after `Brain::show_workings(true)`, as it costs time.
/// Everything is on the map, in metres.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Workings {
    /// The particle filter's guesses of where the robot is: x, y, heading in
    /// rad, and weight. The weights add up to 1.
    pub particles: Vec<[f64; 4]>,
    /// The middles of the cells that the last A*, Dijkstra or Theta* search
    /// expanded, in the order it took them.
    pub expanded: Vec<[f64; 2]>,
    /// The branches of the last RRT* tree: from and to.
    pub tree: Vec<[[f64; 2]; 2]>,
    /// The ways that DWA imagined for the speeds it tried last.
    pub trajectories: Vec<Vec<[f64; 2]>>,
    /// Which of `trajectories` it chose, if it found a safe one.
    pub chosen: Option<usize>,
}
