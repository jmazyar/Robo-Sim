//! A robot camera's pictures, turned into what a window can show.

use anyhow::{Context, anyhow, bail, ensure};
use robo_msgs::{CompressedImage, Image, LaserScan, PointCloud2};
use zune_core::bytestream::ZCursor;
use zune_core::colorspace::ColorSpace;
use zune_core::options::DecoderOptions;
use zune_jpeg::JpegDecoder;

/// Depth pictures show this far, in metres: near is light, far is dark.
const DEPTH: f32 = 5.0;
/// More points than this make the app slow, so only some of them are kept.
const MOST_POINTS: usize = 60_000;

/// A picture with four bytes per pixel: red, green, blue, and opacity.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Picture {
    pub width: usize,
    pub height: usize,
    pub rgba: Vec<u8>,
    /// How far each pixel is, in metres, along the camera's axis, for depth
    /// pictures and simulated cameras: 0 where nothing was measured. Empty
    /// when it is not known.
    pub metres: Vec<f32>,
}

/// How the pixels of an uncompressed picture are stored.
#[derive(Clone, Copy)]
enum Layout {
    Rgb,
    Bgr,
    Rgba,
    Bgra,
    Grey,
    Grey16,
    /// Depth in millimetres.
    Millimetres,
    /// Depth in metres.
    Metres,
}

impl Picture {
    /// From a camera's uncompressed picture.
    pub fn from_image(image: &Image) -> anyhow::Result<Self> {
        use Layout::*;
        let (layout, size) = match image.encoding.as_str() {
            "rgb8" => (Rgb, 3),
            "bgr8" => (Bgr, 3),
            "rgba8" => (Rgba, 4),
            "bgra8" => (Bgra, 4),
            "mono8" | "8UC1" => (Grey, 1),
            "mono16" => (Grey16, 2),
            "16UC1" => (Millimetres, 2),
            "32FC1" => (Metres, 4),
            other => bail!("pictures in '{other}' cannot be shown yet"),
        };
        let (width, height) = (image.width as usize, image.height as usize);
        let step = image.step as usize;
        ensure!(
            width > 0 && step >= width * size && image.data.len() >= step * height,
            "the camera's picture is incomplete"
        );
        let big = image.is_bigendian != 0;
        let two = |p: &[u8]| {
            let bytes = [p[0], p[1]];
            if big {
                u16::from_be_bytes(bytes)
            } else {
                u16::from_le_bytes(bytes)
            }
        };
        let mut rgba = Vec::with_capacity(width * height * 4);
        let mut metres = Vec::new();
        for row in image.data.chunks(step).take(height) {
            for p in row[..width * size].chunks_exact(size) {
                rgba.extend(match layout {
                    Rgb => [p[0], p[1], p[2], 255],
                    Bgr => [p[2], p[1], p[0], 255],
                    Rgba => [p[0], p[1], p[2], p[3]],
                    Bgra => [p[2], p[1], p[0], p[3]],
                    Grey => [p[0], p[0], p[0], 255],
                    Grey16 => {
                        let v = (two(p) >> 8) as u8;
                        [v, v, v, 255]
                    }
                    Millimetres => {
                        let m = f32::from(two(p)) / 1000.0;
                        metres.push(m);
                        shade(m)
                    }
                    Metres => {
                        let bytes = [p[0], p[1], p[2], p[3]];
                        let m = if big {
                            f32::from_be_bytes(bytes)
                        } else {
                            f32::from_le_bytes(bytes)
                        };
                        let m = if m.is_finite() { m } else { 0.0 };
                        metres.push(m);
                        shade(m)
                    }
                });
            }
        }
        Ok(Self {
            width,
            height,
            rgba,
            metres,
        })
    }

    /// From distances in metres, row by row, as a depth camera measures them.
    /// 0 where nothing was measured.
    pub fn from_depth(width: usize, height: usize, metres: &[f32]) -> Self {
        Self {
            width,
            height,
            rgba: metres.iter().flat_map(|m| shade(*m)).collect(),
            metres: metres.to_vec(),
        }
    }

    /// From a camera's compressed picture. Only JPEG, which most cameras send.
    pub fn from_compressed(image: &CompressedImage) -> anyhow::Result<Self> {
        let format = image.format.to_lowercase();
        if !format.is_empty() && !format.contains("jpeg") && !format.contains("jpg") {
            bail!("pictures in '{}' cannot be shown yet", image.format);
        }
        let colours = ColorSpace::RGBA;
        let options = DecoderOptions::default().jpeg_set_out_colorspace(colours);
        let mut decoder = JpegDecoder::new_with_options(ZCursor::new(&image.data), options);
        let pixels = decoder
            .decode()
            .map_err(|e| anyhow!("the camera's picture cannot be read: {e:?}"))?;
        let (width, height) = decoder.dimensions().context("the picture has no size")?;
        let size = pixels.len() / (width * height).max(1);
        ensure!(
            size > 0 && pixels.len() == size * width * height,
            "the camera's picture is incomplete"
        );
        // Some pictures say themselves how they are stored, so this is not
        // always the RGBA that was asked for.
        let rgba = match size {
            4 => pixels,
            size @ (1 | 3) => opaque(&pixels, size),
            _ => bail!("the camera's picture has colours that cannot be shown"),
        };
        Ok(Self {
            width,
            height,
            rgba,
            metres: Vec::new(),
        })
    }

    /// A laser scan of the row of a depth picture that looks level, as
    /// depthimage_to_laserscan makes one, for a depth camera that serves as
    /// the robot's scanner. `lidar` has the rays, as the robot file makes
    /// them of the camera. Pixels in the picture are measured along the
    /// camera's axis, so each is turned into the distance along its ray.
    pub fn scan(
        &self,
        camera: &robo_msgs::Camera,
        lidar: &robo_msgs::Lidar,
        header: robo_msgs::Header,
    ) -> LaserScan {
        let w = self.width;
        let tilt = camera.tilt.to_radians();
        let focal = w as f64 / 2.0 / (camera.fov.to_radians() / 2.0).tan();
        // Above the middle when the camera looks down.
        let level = self.height as f64 / 2.0 - focal * tilt.tan();
        let row = level.clamp(0.0, self.height.saturating_sub(1) as f64) as usize;
        let wide = lidar.fov.to_radians();
        let rays = lidar.rays.max(2);
        let step = wide / (rays - 1) as f64;
        let start = -wide / 2.0;
        let measure = |i: usize| {
            // To the left is to smaller columns.
            let side = (start + i as f64 * step).tan() / tilt.cos();
            let column = w as f64 / 2.0 - focal * side;
            if !(0.0..=w as f64).contains(&column) {
                return f32::INFINITY;
            }
            let column = (column as usize).min(w - 1);
            let depth = self.metres.get(row * w + column).copied();
            let depth = f64::from(depth.unwrap_or(0.0));
            if !depth.is_finite() || depth <= 0.0 {
                return f32::INFINITY;
            }
            let range = (depth / tilt.cos()).hypot(depth * side);
            if range > lidar.range {
                f32::INFINITY
            } else {
                range as f32
            }
        };
        LaserScan {
            header,
            angle_min: start as f32,
            angle_max: (start + step * (rays - 1) as f64) as f32,
            angle_increment: step as f32,
            time_increment: 0.0,
            scan_time: 0.0,
            range_min: lidar.min_range as f32,
            range_max: lidar.range as f32,
            ranges: (0..rays).map(measure).collect(),
            intensities: Vec::new(),
        }
    }
}

/// A depth picture's pixel that is `metres` away.
fn shade(metres: f32) -> [u8; 4] {
    if metres <= 0.0 {
        // Nothing was measured.
        return [0, 0, 0, 255];
    }
    let far = (metres / DEPTH).clamp(0.0, 1.0);
    let v = ((1.0 - far) * 255.0).round() as u8;
    [v, v, v, 255]
}

/// Points measured in 3D, from the sensor, in the robot's axes: x ahead, y
/// left and z up.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Cloud {
    pub points: Vec<[f32; 3]>,
    /// The sensor's frame, as the robot names it.
    pub frame: String,
}

impl Cloud {
    pub fn from_msg(msg: &PointCloud2) -> anyhow::Result<Self> {
        let mut points = msg.points()?;
        if points.len() > MOST_POINTS {
            let every = points.len().div_ceil(MOST_POINTS);
            points = points.into_iter().step_by(every).collect();
        }
        let frame = msg.header.frame_id.clone();
        // Cameras' optical frames have z ahead, x right and y down.
        if frame.contains("optical") {
            for p in &mut points {
                *p = [p[2], -p[0], -p[1]];
            }
        }
        Ok(Self { points, frame })
    }

    /// A laser scan of the points between `band` metres below and above the
    /// sensor, as pointcloud_to_laserscan makes one, for a 3D lidar that
    /// serves as the robot's scanner. `lidar` has the rays, all the way
    /// around or as wide as the 3D lidar looks, as the robot file makes them
    /// of it: each keeps the nearest point in its direction, and reads
    /// infinity without one.
    pub fn scan(
        &self,
        lidar: &robo_msgs::Lidar,
        band: [f32; 2],
        header: robo_msgs::Header,
    ) -> LaserScan {
        let rays = lidar.rays.max(1);
        let full = lidar.fov >= 360.0;
        let (start, step) = if full {
            (-std::f32::consts::PI, std::f32::consts::TAU / rays as f32)
        } else {
            let wide = (lidar.fov.max(1.0) as f32).to_radians();
            (-wide / 2.0, wide / (rays - 1).max(1) as f32)
        };
        let (near, far) = (lidar.min_range as f32, lidar.range as f32);
        let mut ranges = vec![f32::INFINITY; rays];
        for &[x, y, z] in &self.points {
            let range = x.hypot(y);
            if !(band[0]..=band[1]).contains(&z) || !(near..=far).contains(&range) {
                continue;
            }
            // The ray nearest its direction: all the way around, past the
            // last is the first; narrower, beside it is none.
            let ray = ((y.atan2(x) - start) / step).round();
            if !full && !(0.0..rays as f32).contains(&ray) {
                continue;
            }
            let ray = ray as usize % rays;
            ranges[ray] = ranges[ray].min(range);
        }
        LaserScan {
            header,
            angle_min: start,
            angle_max: start + step * (rays - 1) as f32,
            angle_increment: step,
            range_min: near,
            range_max: far,
            ranges,
            ..Default::default()
        }
    }
}

/// How far below and above a 3D lidar `height` metres above the floor the
/// points that make its scan may be: from 10 cm above the floor, so that the
/// floor is not taken for a wall, to 30 cm above the lidar.
pub(crate) fn scan_band(height: f64) -> [f32; 2] {
    let below = (height - 0.1).clamp(0.05, 1.0);
    [-below as f32, 0.3]
}

/// Pixels of `size` bytes, grey or red, green and blue, made fully opaque.
fn opaque(pixels: &[u8], size: usize) -> Vec<u8> {
    let mut out = Vec::with_capacity(pixels.len() / size * 4);
    for p in pixels.chunks_exact(size) {
        let [r, g, b] = match size {
            1 => [p[0]; 3],
            _ => [p[0], p[1], p[2]],
        };
        out.extend([r, g, b, 255]);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn image(encoding: &str, width: u32, step: u32, data: Vec<u8>) -> Image {
        Image {
            encoding: encoding.into(),
            width,
            height: data.len() as u32 / step,
            step,
            data,
            ..Default::default()
        }
    }

    #[test]
    fn colours_come_out_in_the_right_order() {
        // Two rows of one pixel, with a spare byte at the end of each row.
        let bgr = image("bgr8", 1, 4, vec![1, 2, 3, 0, 4, 5, 6, 0]);
        let picture = Picture::from_image(&bgr).unwrap();
        assert_eq!((picture.width, picture.height), (1, 2));
        assert_eq!(picture.rgba, [3, 2, 1, 255, 6, 5, 4, 255]);
        let rgb = image("rgb8", 2, 6, vec![1, 2, 3, 4, 5, 6]);
        let picture = Picture::from_image(&rgb).unwrap();
        assert_eq!(picture.rgba, [1, 2, 3, 255, 4, 5, 6, 255]);
        let grey = image("mono8", 2, 2, vec![7, 9]);
        let picture = Picture::from_image(&grey).unwrap();
        assert_eq!(picture.rgba, [7, 7, 7, 255, 9, 9, 9, 255]);
    }

    #[test]
    fn depth_pictures_make_laser_scans() {
        // A wall 2 m ahead, straight across, and nothing measured on the left.
        let (w, h) = (64, 48);
        let mut metres = vec![2.0; w * h];
        for row in metres.chunks_mut(w) {
            row[..4].fill(0.0);
        }
        let picture = Picture {
            width: w,
            height: h,
            rgba: Vec::new(),
            metres,
        };
        let camera = robo_msgs::Camera::at([0.3, 0.0, 0.2], 0.0);
        let lidar = robo_msgs::Lidar::from_camera(&camera);
        let scan = picture.scan(&camera, &lidar, Default::default());
        let n = scan.ranges.len();
        assert_eq!(n, lidar.rays);
        assert!((scan.ranges[n / 2] - 2.0).abs() < 0.01);
        // Further along the rays at the side, as far as the wall is ahead.
        let angle = scan.angle_min + scan.angle_increment;
        let side = (2.0 / angle.cos() - scan.ranges[1]).abs();
        assert!(side < 0.05, "{:?}", scan.ranges[1]);
        assert!(scan.ranges[n - 1].is_infinite());
        // Looking down, the level row is higher up.
        let mut camera = camera;
        camera.tilt = 20.0;
        let scan = picture.scan(&camera, &lidar, Default::default());
        let ahead = scan.ranges[n / 2];
        assert!((ahead - 2.0 / 20f32.to_radians().cos()).abs() < 0.01);
    }

    #[test]
    fn depth_is_light_near_and_black_where_nothing_was_measured() {
        let mm = [0u16, 1000, 9000].iter().flat_map(|v| v.to_le_bytes());
        let depth = image("16UC1", 3, 6, mm.collect());
        let picture = Picture::from_image(&depth).unwrap();
        let grey: Vec<u8> = picture.rgba.chunks(4).map(|p| p[0]).collect();
        // Nothing, 1 m, and farther than shown.
        assert_eq!(grey, [0, 204, 0]);
    }

    #[test]
    fn optical_frames_are_turned_to_the_robot_s_axes() {
        let header = robo_msgs::Header::new(0.0, "camera_depth_optical_frame");
        let msg = PointCloud2::from_points(header, &[[0.1, 0.2, 3.0]]);
        let cloud = Cloud::from_msg(&msg).unwrap();
        // 3 m ahead, 0.1 m to the right and 0.2 m down.
        assert_eq!(cloud.points, [[3.0, -0.1, -0.2]]);
        let many = vec![[1.0, 0.0, 0.0]; MOST_POINTS * 2 + 1];
        let msg = PointCloud2::from_points(robo_msgs::Header::default(), &many);
        assert!(Cloud::from_msg(&msg).unwrap().points.len() <= MOST_POINTS);
    }

    #[test]
    fn clouds_make_laser_scans() {
        // A wall 2 m ahead, the floor, a lamp high up on the left, and a box
        // too near on the right.
        let mut points = Vec::new();
        for i in -10..=10 {
            let y = i as f32 * 0.1;
            points.extend([[2.0, y, -0.2], [2.0, y, 0.0], [2.0, y, 0.2]]);
        }
        points.extend([[1.0, 0.0, -0.5], [0.0, 1.0, 1.5], [0.0, -0.05, 0.0]]);
        let cloud = Cloud {
            points,
            frame: "lidar_3d".into(),
        };
        let mut lidar_3d = robo_msgs::Lidar3d::at([0.0, 0.0, 0.5]);
        lidar_3d.rays = 360;
        let lidar = robo_msgs::Lidar::from_lidar_3d(&lidar_3d);
        let band = scan_band(lidar.position[2]);
        assert!((band[0] + 0.4).abs() < 1e-6 && band[1] == 0.3, "{band:?}");
        let scan = cloud.scan(&lidar, band, Default::default());
        assert_eq!(scan.ranges.len(), 360);
        // Ahead is the middle ray, as in the simulation's scans.
        let ahead = scan.ranges[180];
        assert!((ahead - 2.0).abs() < 1e-4, "ahead: {ahead}");
        let edge = scan.ranges[180 + 27];
        assert!((edge - 2.0f32.hypot(1.0)).abs() < 0.05, "edge: {edge}");
        // The floor, the lamp and the box nearer than min_range are left out.
        assert!(scan.ranges[270].is_infinite());
        assert!(scan.ranges[90].is_infinite());
        assert_eq!(scan.ranges.iter().filter(|r| r.is_finite()).count(), 21);
        // Low on the robot, it still keeps above the floor.
        let low = scan_band(0.1);
        assert!((low[0] + 0.05).abs() < 1e-6, "{low:?}");
    }

    #[test]
    fn bad_pictures_are_refused() {
        let mut short = image("rgb8", 2, 6, vec![1, 2, 3]);
        short.height = 1;
        assert!(Picture::from_image(&short).is_err());
        let unknown = image("yuv422", 1, 2, vec![0, 0]);
        assert!(Picture::from_image(&unknown).is_err());
        let png = CompressedImage {
            format: "png".into(),
            ..Default::default()
        };
        assert!(Picture::from_compressed(&png).is_err());
        let broken = CompressedImage {
            format: "jpeg".into(),
            data: vec![0xFF, 0xD8, 1, 2, 3],
            ..Default::default()
        };
        assert!(Picture::from_compressed(&broken).is_err());
    }
}
