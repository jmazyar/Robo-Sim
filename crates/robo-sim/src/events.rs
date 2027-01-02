//! What an event camera sees: instead of whole pictures, which pixels got
//! brighter or darker since it last looked, as neuromorphic (DVS) cameras
//! tell. Worked out from the simulated camera's picture, only when asked.

use crate::Simulation;
use robo_msgs::{Camera, EventCamera};

/// An event camera is traced at most at about this many pixels: a
/// DAVIS346's. Larger sensors are seen coarser, in their proportions.
const MOST_PIXELS: usize = 346 * 260;
/// The grey of a pixel that did not change, in a picture of the events.
const UNCHANGED: u8 = 128;

/// Which pixels of an event camera got brighter or darker.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Events {
    /// The pixels across and down that it was traced at: its own, or fewer
    /// for a large sensor.
    pub width: usize,
    pub height: usize,
    /// The pixels that got brighter, and those that got darker: x and y
    /// from the top left.
    pub brighter: Vec<[u32; 2]>,
    pub darker: Vec<[u32; 2]>,
    /// Seconds since the picture that it compared with: 0 for the first.
    pub seconds: f64,
}

/// What an event camera saw last, which the caller keeps for each camera
/// and gives again: the first look tells no events.
#[derive(Clone, Debug, Default)]
pub struct EventMemory {
    size: [usize; 2],
    /// Each pixel's brightness when it last told, as its logarithm.
    levels: Vec<f32>,
    time: f64,
}

impl Events {
    /// How many pixels changed.
    pub fn count(&self) -> usize {
        self.brighter.len() + self.darker.len()
    }

    /// A picture of them: grey, white where a pixel got brighter and black
    /// where it got darker. Red, green, blue and opacity, row by row.
    pub fn rgba(&self) -> Vec<u8> {
        let mut rgba = [UNCHANGED, UNCHANGED, UNCHANGED, 255].repeat(self.width * self.height);
        let mut mark = |p: &[u32; 2], v: u8| {
            let k = 4 * (p[1] as usize * self.width + p[0] as usize);
            if let Some(pixel) = rgba.get_mut(k..k + 3) {
                pixel.fill(v);
            }
        };
        for p in &self.brighter {
            mark(p, 255);
        }
        for p in &self.darker {
            mark(p, 0);
        }
        rgba
    }
}

/// The pixels to trace for a sensor of `size`: at most `MOST_PIXELS`.
fn traced([w, h]: [usize; 2]) -> [usize; 2] {
    let share = (MOST_PIXELS as f64 / (w * h).max(1) as f64).sqrt().min(1.0);
    [w, h].map(|v| ((v as f64 * share) as usize).max(1))
}

/// How bright a pixel is, as the logarithm of its light, as an event
/// camera's pixels measure it.
fn level(&[r, g, b, _]: &[u8; 4]) -> f32 {
    let [r, g, b] = [r, g, b].map(f32::from);
    ((0.299 * r + 0.587 * g + 0.114 * b) / 255.0 + 0.02).ln()
}

impl Simulation {
    /// Which pixels of `camera` on the `i`th robot got brighter or darker
    /// than `memory` saw them, by more than its threshold. Still things show
    /// nothing; edges that move do. The first look, one after the camera
    /// changed its size, or one after a restart, only fills `memory`.
    pub fn events_of(&self, i: usize, camera: &EventCamera, memory: &mut EventMemory) -> Events {
        if i >= self.bodies.len() {
            return Events::default();
        }
        let seeing = Camera {
            yaw: camera.yaw,
            fov: camera.fov,
            size: traced(camera.size),
            range: camera.range,
            depth: false,
            name: camera.called().to_owned(),
            on: camera.on.clone(),
            ..Camera::at(camera.position, camera.tilt)
        };
        let look = self.look_of(i, &seeing);
        let (width, height) = (look.width, look.height);
        let now = self.time();
        let levels = look.rgba.as_chunks::<4>().0.iter().map(level);
        let mut events = Events {
            width,
            height,
            ..Events::default()
        };
        // After a restart, time went back: what it saw was another scene.
        let resized = memory.size != [width, height] || memory.levels.len() != width * height;
        if resized || now < memory.time {
            *memory = EventMemory {
                size: [width, height],
                levels: levels.collect(),
                time: now,
            };
            return events;
        }
        let threshold = camera.threshold as f32;
        for (k, (seen, was)) in levels.zip(&mut memory.levels).enumerate() {
            let change = seen - *was;
            if change.abs() <= threshold {
                continue;
            }
            // A pixel that told measures from its new brightness on.
            *was = seen;
            let at = [(k % width) as u32, (k / width) as u32];
            match change > 0.0 {
                true => events.brighter.push(at),
                false => events.darker.push(at),
            }
        }
        events.seconds = now - memory.time;
        memory.time = now;
        events
    }
}
