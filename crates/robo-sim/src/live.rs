//! What comes from outside the simulation in the place of a simulated
//! sensor's measurements: a webcam's pictures for a camera, or a ROS 2
//! topic's scans for a laser scanner. The robot still moves in the simulated
//! scene; only what those sensors measure is real.

use robo_msgs::{Header, Imu, LaserScan};
use std::collections::HashMap;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

/// Scans and IMU readings older than this are not used: the simulated
/// sensor's are, until new ones come.
pub const FRESH: Duration = Duration::from_secs(1);

/// A picture, with four bytes per pixel: red, green, blue and opacity, row
/// by row from the top left.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Frame {
    pub width: usize,
    pub height: usize,
    pub rgba: Vec<u8>,
}

/// The measurements from outside for one robot, by the names of the sensors
/// they replace.
#[derive(Debug, Default)]
struct Own {
    pictures: HashMap<String, Arc<Frame>>,
    scans: HashMap<String, (LaserScan, Instant)>,
    imu: Option<(Imu, Instant)>,
}

/// The measurements from outside, of each robot by its number, the first
/// one first.
#[derive(Debug, Default)]
pub struct Feeds {
    robots: Vec<Own>,
    /// Counts up with everything that arrives or goes.
    count: u64,
}

impl Feeds {
    /// The `robot`th robot's own, made when it has none yet.
    fn own(&mut self, robot: usize) -> &mut Own {
        if self.robots.len() <= robot {
            self.robots.resize_with(robot + 1, Own::default);
        }
        &mut self.robots[robot]
    }

    /// The camera called `camera` of the first robot shows `frame` from now
    /// on, or with none what it sees in the simulation again.
    pub fn set_picture(&mut self, camera: &str, frame: Option<Frame>) {
        self.set_picture_of(0, camera, frame.map(Arc::new));
    }

    /// The same, for the `robot`th robot. One picture can go to several
    /// cameras without being copied.
    pub fn set_picture_of(&mut self, robot: usize, camera: &str, frame: Option<Arc<Frame>>) {
        let own = self.own(robot);
        match frame {
            Some(frame) => own.pictures.insert(camera.to_owned(), frame),
            None => own.pictures.remove(camera),
        };
        self.count += 1;
    }

    /// The laser scanner called `lidar` of the first robot measures `scan`,
    /// or with none what it measures in the simulation again.
    pub fn set_scan(&mut self, lidar: &str, scan: Option<LaserScan>) {
        self.set_scan_of(0, lidar, scan);
    }

    /// The same, for the `robot`th robot.
    pub fn set_scan_of(&mut self, robot: usize, lidar: &str, scan: Option<LaserScan>) {
        let own = self.own(robot);
        match scan {
            Some(scan) => own.scans.insert(lidar.to_owned(), (scan, Instant::now())),
            None => own.scans.remove(lidar),
        };
        self.count += 1;
    }

    /// The IMU of the first robot measures `imu`, or with none what it
    /// measures in the simulation again.
    pub fn set_imu(&mut self, imu: Option<Imu>) {
        self.set_imu_of(0, imu);
    }

    /// The same, for the `robot`th robot.
    pub fn set_imu_of(&mut self, robot: usize, imu: Option<Imu>) {
        self.own(robot).imu = imu.map(|imu| (imu, Instant::now()));
        self.count += 1;
    }
}

/// Measurements from outside, shared between whoever brings them and the
/// simulation that uses them.
#[derive(Clone, Debug, Default)]
pub struct Live(Arc<Mutex<Feeds>>);

impl Live {
    /// Changes the measurements, such as with [`Feeds::set_picture`].
    pub fn edit<T>(&self, change: impl FnOnce(&mut Feeds) -> T) -> T {
        change(&mut self.feeds())
    }

    fn feeds(&self) -> MutexGuard<'_, Feeds> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Whether both are the same.
    pub fn same(&self, other: &Live) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }

    /// Counts up with everything that arrives or goes, to tell when to look
    /// again.
    pub fn count(&self) -> u64 {
        self.feeds().count
    }

    /// The newest picture for the first robot's camera called `camera`, if
    /// one came.
    pub fn picture(&self, camera: &str) -> Option<Arc<Frame>> {
        self.picture_of(0, camera)
    }

    /// The same, for the `robot`th robot.
    pub fn picture_of(&self, robot: usize, camera: &str) -> Option<Arc<Frame>> {
        let feeds = self.feeds();
        feeds.robots.get(robot)?.pictures.get(camera).cloned()
    }

    /// The newest scan for the first robot's scanner called `lidar`, if it
    /// is fresh, stamped `header`.
    pub fn scan(&self, lidar: &str, header: Header) -> Option<LaserScan> {
        self.scan_of(0, lidar, header)
    }

    /// The same, for the `robot`th robot.
    pub fn scan_of(&self, robot: usize, lidar: &str, header: Header) -> Option<LaserScan> {
        let feeds = self.feeds();
        let (scan, at) = feeds.robots.get(robot)?.scans.get(lidar)?;
        (at.elapsed() < FRESH).then(|| LaserScan {
            header,
            ..scan.clone()
        })
    }

    /// The newest IMU reading of the first robot, if it is fresh, stamped
    /// `header`.
    pub fn imu(&self, header: Header) -> Option<Imu> {
        self.imu_of(0, header)
    }

    /// The same, for the `robot`th robot.
    pub fn imu_of(&self, robot: usize, header: Header) -> Option<Imu> {
        let feeds = self.feeds();
        let (imu, at) = feeds.robots.get(robot)?.imu.as_ref()?;
        (at.elapsed() < FRESH).then(|| Imu {
            header,
            ..imu.clone()
        })
    }
}

/// `frame` at `width` x `height`: the middle of it, as much as has that
/// shape, scaled to fill it, so that nothing looks stretched.
pub fn fit(frame: &Frame, width: usize, height: usize) -> Vec<u8> {
    let (fw, fh) = (frame.width, frame.height);
    let whole = fw > 0 && fh > 0 && frame.rgba.len() >= fw * fh * 4;
    if !whole || width == 0 || height == 0 {
        return [0, 0, 0, 255].repeat(width * height);
    }
    if (fw, fh) == (width, height) {
        return frame.rgba[..fw * fh * 4].to_vec();
    }
    // The part of the frame that has the wanted shape.
    let (cw, ch) = if fw * height > width * fh {
        ((fh * width / height).max(1), fh)
    } else {
        (fw, (fw * height / width).max(1))
    };
    let (left, top) = ((fw - cw) / 2, (fh - ch) / 2);
    let mut rgba = Vec::with_capacity(width * height * 4);
    for v in 0..height {
        let y = top + (v * ch + ch / 2) / height;
        for u in 0..width {
            let x = left + (u * cw + cw / 2) / width;
            let at = (y * fw + x) * 4;
            rgba.extend_from_slice(&frame.rgba[at..at + 4]);
        }
    }
    rgba
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A frame whose red is its column and green its row.
    fn grid(width: usize, height: usize) -> Frame {
        let rgba = (0..height)
            .flat_map(|y| (0..width).flat_map(move |x| [x as u8, y as u8, 0, 255]))
            .collect();
        Frame {
            width,
            height,
            rgba,
        }
    }

    #[test]
    fn a_frame_of_the_right_size_stays_the_same() {
        let frame = grid(4, 3);
        assert_eq!(fit(&frame, 4, 3), frame.rgba);
    }

    #[test]
    fn a_wide_frame_loses_its_sides() {
        // 8 x 2 into 2 x 2: the middle 2 x 2, columns 3 and 4.
        let out = fit(&grid(8, 2), 2, 2);
        assert_eq!(out.len(), 2 * 2 * 4);
        let reds: Vec<u8> = out.chunks(4).map(|p| p[0]).collect();
        assert_eq!(reds, [3, 4, 3, 4]);
        let greens: Vec<u8> = out.chunks(4).map(|p| p[1]).collect();
        assert_eq!(greens, [0, 0, 1, 1]);
    }

    #[test]
    fn a_tall_frame_loses_its_top_and_bottom_and_is_scaled() {
        // 2 x 8 into 4 x 4: rows 3 and 4, each pixel twice.
        let out = fit(&grid(2, 8), 4, 4);
        let greens: Vec<u8> = out.chunks(4).step_by(4).map(|p| p[1]).collect();
        assert_eq!(greens, [3, 3, 4, 4]);
        let reds: Vec<u8> = out.chunks(4).take(4).map(|p| p[0]).collect();
        assert_eq!(reds, [0, 0, 1, 1]);
    }

    #[test]
    fn a_broken_frame_gives_black() {
        let broken = Frame {
            width: 5,
            height: 5,
            rgba: vec![1; 3],
        };
        assert_eq!(fit(&broken, 1, 2), [0, 0, 0, 255, 0, 0, 0, 255]);
    }

    #[test]
    fn old_scans_are_not_used() {
        let live = Live::default();
        assert!(live.scan("laser", Header::default()).is_none());
        let scan = LaserScan {
            ranges: vec![1.0],
            ..Default::default()
        };
        live.edit(|f| f.set_scan("front", Some(scan)));
        let header = Header::new(2.0, "laser");
        let got = live.scan("front", header.clone()).unwrap_or_default();
        assert_eq!((got.header, got.ranges), (header, vec![1.0]));
        live.edit(|f| {
            if let Some(kept) = f.own(0).scans.get_mut("front") {
                kept.1 -= FRESH * 2;
            }
        });
        assert!(live.scan("front", Header::default()).is_none());
        assert_eq!(live.count(), 1);
    }

    #[test]
    fn pictures_come_and_go() {
        let live = Live::default();
        live.edit(|f| f.set_picture("front", Some(grid(2, 2))));
        assert_eq!(live.picture("front").map(|f| f.width), Some(2));
        assert!(live.same(&live.clone()) && !live.same(&Live::default()));
        live.edit(|f| f.set_picture("front", None));
        assert!(live.picture("front").is_none());
        assert_eq!(live.count(), 2);
    }

    #[test]
    fn each_robot_has_its_own() {
        let live = Live::default();
        let frame = Arc::new(grid(2, 2));
        live.edit(|f| {
            f.set_picture_of(2, "front", Some(Arc::clone(&frame)));
            f.set_picture_of(1, "front", Some(Arc::clone(&frame)));
            f.set_imu_of(1, Some(Imu::default()));
        });
        // The same picture for two robots, not copied.
        let [one, two] = [1, 2].map(|i| live.picture_of(i, "front"));
        assert!(one.zip(two).is_some_and(|(a, b)| Arc::ptr_eq(&a, &b)));
        // The first robot's and a robot's without any stay simulated.
        assert!(live.picture("front").is_none());
        assert!(live.picture_of(5, "front").is_none());
        assert!(live.imu(Header::default()).is_none());
        assert!(live.imu_of(1, Header::default()).is_some());
        assert!(live.imu_of(2, Header::default()).is_none());
        live.edit(|f| f.set_picture_of(1, "front", None));
        assert!(live.picture_of(1, "front").is_none());
        assert!(live.picture_of(2, "front").is_some());
    }
}
