//! A robot camera's pictures, turned into what a window can show.

use anyhow::{Context, anyhow, bail, ensure};
use robo_msgs::{CompressedImage, Image};
use zune_core::bytestream::ZCursor;
use zune_core::colorspace::ColorSpace;
use zune_core::options::DecoderOptions;
use zune_jpeg::JpegDecoder;

/// Depth pictures show this far, in metres: near is light, far is dark.
const DEPTH: f32 = 5.0;

/// A picture with four bytes per pixel: red, green, blue, and opacity.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Picture {
    pub width: usize,
    pub height: usize,
    pub rgba: Vec<u8>,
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
        let depth = |metres: f32| {
            let far = (metres / DEPTH).clamp(0.0, 1.0);
            let mut v = ((1.0 - far) * 255.0).round() as u8;
            if metres <= 0.0 {
                // Nothing was measured.
                v = 0;
            }
            [v, v, v, 255]
        };
        let mut rgba = Vec::with_capacity(width * height * 4);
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
                    Millimetres => depth(f32::from(two(p)) / 1000.0),
                    Metres => {
                        let bytes = [p[0], p[1], p[2], p[3]];
                        let m = if big {
                            f32::from_be_bytes(bytes)
                        } else {
                            f32::from_le_bytes(bytes)
                        };
                        depth(if m.is_finite() { m } else { 0.0 })
                    }
                });
            }
        }
        Ok(Self {
            width,
            height,
            rgba,
        })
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
        })
    }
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
    fn depth_is_light_near_and_black_where_nothing_was_measured() {
        let mm = [0u16, 1000, 9000].iter().flat_map(|v| v.to_le_bytes());
        let depth = image("16UC1", 3, 6, mm.collect());
        let picture = Picture::from_image(&depth).unwrap();
        let grey: Vec<u8> = picture.rgba.chunks(4).map(|p| p[0]).collect();
        // Nothing, 1 m, and farther than shown.
        assert_eq!(grey, [0, 204, 0]);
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
