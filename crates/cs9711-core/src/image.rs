//! Grayscale image utilities, contrast enhancement, quality checks, and PGM I/O.

use crate::protocol::{Error, Result};

/// 8-bit single-channel row-major grayscale image.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GrayImage {
    pub width: usize,
    pub height: usize,
    pub pixels: Vec<u8>,
}

impl GrayImage {
    pub fn new(width: usize, height: usize, pixels: Vec<u8>) -> Result<Self> {
        if pixels.len() != width.saturating_mul(height) {
            return Err(Error::InvalidFrameSize {
                expected: width.saturating_mul(height),
                actual: pixels.len(),
            });
        }
        Ok(Self {
            width,
            height,
            pixels,
        })
    }

    pub fn filled(width: usize, height: usize, value: u8) -> Self {
        Self {
            width,
            height,
            pixels: vec![value; width * height],
        }
    }

    #[inline]
    pub fn get(&self, x: usize, y: usize) -> u8 {
        self.pixels[y * self.width + x]
    }

    pub fn min_max(&self) -> (u8, u8) {
        let mut lo = u8::MAX;
        let mut hi = u8::MIN;
        for &p in &self.pixels {
            if p < lo {
                lo = p;
            }
            if p > hi {
                hi = p;
            }
        }
        (lo, hi)
    }

    pub fn mean(&self) -> f32 {
        if self.pixels.is_empty() {
            return 0.0;
        }
        let sum: u64 = self.pixels.iter().map(|&p| p as u64).sum();
        sum as f32 / self.pixels.len() as f32
    }

    pub fn stddev(&self) -> f32 {
        if self.pixels.is_empty() {
            return 0.0;
        }
        let m = self.mean();
        let var: f32 = self
            .pixels
            .iter()
            .map(|&p| {
                let d = p as f32 - m;
                d * d
            })
            .sum::<f32>()
            / self.pixels.len() as f32;
        var.sqrt()
    }

    /// Mean gradient magnitude (Sobel-like central difference) — higher for sharp ridge images.
    pub fn gradient_energy(&self) -> f32 {
        if self.width < 3 || self.height < 3 {
            return 0.0;
        }
        let mut acc = 0.0f32;
        let mut count = 0u32;
        for y in 1..self.height - 1 {
            for x in 1..self.width - 1 {
                let gx = self.get(x + 1, y) as f32 - self.get(x - 1, y) as f32;
                let gy = self.get(x, y + 1) as f32 - self.get(x, y - 1) as f32;
                acc += (gx * gx + gy * gy).sqrt();
                count += 1;
            }
        }
        if count == 0 {
            0.0
        } else {
            acc / count as f32
        }
    }

    /// Returns true if the frame appears to contain a finger rather than blank/saturated noise.
    pub fn has_finger(&self) -> bool {
        if self.pixels.is_empty() {
            return false;
        }
        let sd = self.stddev();
        let energy = self.gradient_energy();
        sd >= 10.0 && energy >= 8.0
    }

    /// Normalized quality score in `[0.0, 1.0]`.
    pub fn quality_score(&self) -> f32 {
        let sd_score = (self.stddev() / 48.0).clamp(0.0, 1.0);
        let grad_score = (self.gradient_energy() / 55.0).clamp(0.0, 1.0);
        (0.45 * sd_score + 0.55 * grad_score).clamp(0.0, 1.0)
    }

    /// Robust percentile stretch (2%..98%) to suppress isolated dead pixels.
    pub fn normalize(&self) -> GrayImage {
        if self.pixels.is_empty() {
            return self.clone();
        }
        let mut hist = [0usize; 256];
        for &p in &self.pixels {
            hist[p as usize] += 1;
        }
        let total = self.pixels.len();
        let lo_target = (total as f32 * 0.02) as usize;
        let hi_target = (total as f32 * 0.98) as usize;

        let mut acc = 0usize;
        let mut lo = 0u8;
        for (i, &c) in hist.iter().enumerate() {
            acc += c;
            if acc >= lo_target {
                lo = i as u8;
                break;
            }
        }

        acc = 0;
        let mut hi = 255u8;
        for (i, &c) in hist.iter().enumerate() {
            acc += c;
            if acc >= hi_target {
                hi = i as u8;
                break;
            }
        }

        if hi <= lo {
            return self.clone();
        }

        let span = (hi - lo) as f32;
        let pixels = self
            .pixels
            .iter()
            .map(|&p| {
                let v = ((p.clamp(lo, hi) - lo) as f32 * 255.0 / span).round();
                v.clamp(0.0, 255.0) as u8
            })
            .collect();

        GrayImage {
            width: self.width,
            height: self.height,
            pixels,
        }
    }

    /// Local mean/variance contrast enhancement to stabilize dry/faint ridge captures.
    pub fn local_contrast_enhance(&self, radius: usize) -> GrayImage {
        if self.width == 0 || self.height == 0 || radius == 0 {
            return self.clone();
        }
        let norm = self.normalize();
        let w = norm.width;
        let h = norm.height;

        // Integral images for O(W*H) local mean and variance
        let iw = w + 1;
        let mut sum = vec![0.0f64; (h + 1) * iw];
        let mut sq_sum = vec![0.0f64; (h + 1) * iw];

        for y in 0..h {
            let mut row_sum = 0.0f64;
            let mut row_sq = 0.0f64;
            for x in 0..w {
                let v = norm.pixels[y * w + x] as f64;
                row_sum += v;
                row_sq += v * v;
                sum[(y + 1) * iw + (x + 1)] = sum[y * iw + (x + 1)] + row_sum;
                sq_sum[(y + 1) * iw + (x + 1)] = sq_sum[y * iw + (x + 1)] + row_sq;
            }
        }

        let mut out = vec![0u8; w * h];
        for y in 0..h {
            let y0 = y.saturating_sub(radius);
            let y1 = (y + radius + 1).min(h);
            for x in 0..w {
                let x0 = x.saturating_sub(radius);
                let x1 = (x + radius + 1).min(w);
                let area = ((x1 - x0) * (y1 - y0)) as f64;

                let s = sum[y1 * iw + x1] - sum[y0 * iw + x1] - sum[y1 * iw + x0] + sum[y0 * iw + x0];
                let q = sq_sum[y1 * iw + x1] - sq_sum[y0 * iw + x1] - sq_sum[y1 * iw + x0]
                    + sq_sum[y0 * iw + x0];
                let mean = s / area;
                let var = (q / area - mean * mean).max(0.0);
                let std = var.sqrt().max(18.0); // floor prevents amplifying flat sensor noise

                let v = norm.pixels[y * w + x] as f64;
                let enhanced = 128.0 + (v - mean) * (58.0 / std);
                out[y * w + x] = enhanced.round().clamp(0.0, 255.0) as u8;
            }
        }

        GrayImage {
            width: w,
            height: h,
            pixels: out,
        }
    }

    /// Bilinear upscale to `(new_width, new_height)` as `f32` in `[0.0, 1.0]`.
    pub fn resize_to_f32(&self, new_width: usize, new_height: usize) -> Vec<f32> {
        let src: Vec<f32> = self.pixels.iter().map(|&p| p as f32 / 255.0).collect();
        let mut dst = vec![0.0f32; new_width * new_height];
        let sx = (self.width as f32) / (new_width as f32);
        let sy = (self.height as f32) / (new_height as f32);
        for y in 0..new_height {
            let fy = ((y as f32 + 0.5) * sy - 0.5).max(0.0);
            for x in 0..new_width {
                let fx = ((x as f32 + 0.5) * sx - 0.5).max(0.0);
                dst[y * new_width + x] = bilinear_sample(&src, self.width, self.height, fx, fy);
            }
        }
        dst
    }

    /// Crop a rectangular sub-image clamped to bounds.
    pub fn crop(&self, x0: usize, y0: usize, width: usize, height: usize) -> GrayImage {
        let w = width.min(self.width.saturating_sub(x0));
        let h = height.min(self.height.saturating_sub(y0));
        let mut pixels = vec![0u8; w * h];
        for y in 0..h {
            let src_start = (y0 + y) * self.width + x0;
            let dst_start = y * w;
            pixels[dst_start..dst_start + w].copy_from_slice(&self.pixels[src_start..src_start + w]);
        }
        GrayImage {
            width: w,
            height: h,
            pixels,
        }
    }

    /// Rotate around image center and translate (primarily for tests & diagnostics).
    pub fn rotate_and_translate(&self, angle_rad: f32, dx: f32, dy: f32) -> GrayImage {
        let src: Vec<f32> = self.pixels.iter().map(|&p| p as f32).collect();
        let cx = (self.width as f32 - 1.0) * 0.5;
        let cy = (self.height as f32 - 1.0) * 0.5;
        let c = angle_rad.cos();
        let s = angle_rad.sin();
        let mut pixels = vec![0u8; self.width * self.height];
        for y in 0..self.height {
            for x in 0..self.width {
                let rx = x as f32 - cx - dx;
                let ry = y as f32 - cy - dy;
                let sx = cx + c * rx + s * ry;
                let sy = cy - s * rx + c * ry;
                let v = if sx < 0.0 || sy < 0.0 || sx >= self.width as f32 - 1.0 || sy >= self.height as f32 - 1.0 {
                    255.0
                } else {
                    bilinear_sample(&src, self.width, self.height, sx, sy)
                };
                pixels[y * self.width + x] = v.round().clamp(0.0, 255.0) as u8;
            }
        }
        GrayImage {
            width: self.width,
            height: self.height,
            pixels,
        }
    }

    /// Encode image as binary PGM (`P5`).
    pub fn to_pgm(&self) -> Vec<u8> {
        let header = format!("P5\n{} {}\n255\n", self.width, self.height);
        let mut out = Vec::with_capacity(header.len() + self.pixels.len());
        out.extend_from_slice(header.as_bytes());
        out.extend_from_slice(&self.pixels);
        out
    }

    /// Decode binary PGM (`P5`) bytes.
    pub fn from_pgm(data: &[u8]) -> Result<Self> {
        let mut pos = 0usize;
        let next_token = |bytes: &[u8], i: &mut usize| -> Result<String> {
            while *i < bytes.len() {
                if bytes[*i].is_ascii_whitespace() {
                    *i += 1;
                } else if bytes[*i] == b'#' {
                    while *i < bytes.len() && bytes[*i] != b'\n' {
                        *i += 1;
                    }
                } else {
                    break;
                }
            }
            let start = *i;
            while *i < bytes.len() && !bytes[*i].is_ascii_whitespace() && bytes[*i] != b'#' {
                *i += 1;
            }
            if *i == start {
                return Err(Error::Protocol("unexpected end of PGM header".into()));
            }
            String::from_utf8(bytes[start..*i].to_vec())
                .map_err(|_| Error::Protocol("invalid UTF-8 in PGM header".into()))
        };

        let magic = next_token(data, &mut pos)?;
        if magic != "P5" {
            return Err(Error::Protocol(format!("unsupported PGM magic: {magic}")));
        }
        let width: usize = next_token(data, &mut pos)?
            .parse()
            .map_err(|_| Error::Protocol("invalid PGM width".into()))?;
        let height: usize = next_token(data, &mut pos)?
            .parse()
            .map_err(|_| Error::Protocol("invalid PGM height".into()))?;
        let maxval: usize = next_token(data, &mut pos)?
            .parse()
            .map_err(|_| Error::Protocol("invalid PGM maxval".into()))?;
        if maxval != 255 {
            return Err(Error::Protocol(format!(
                "unsupported PGM maxval {maxval} (expected 255)"
            )));
        }

        // Exactly one whitespace byte separates maxval from raw raster bytes.
        if pos < data.len() && data[pos].is_ascii_whitespace() {
            pos += 1;
        }
        let expected = width
            .checked_mul(height)
            .ok_or_else(|| Error::Protocol("PGM dimensions overflow".into()))?;
        let raster = &data[pos..];
        if raster.len() != expected {
            return Err(Error::InvalidFrameSize {
                expected,
                actual: raster.len(),
            });
        }

        Ok(Self {
            width,
            height,
            pixels: raster.to_vec(),
        })
    }
}

/// Bilinear interpolation with clamped border addressing.
#[inline]
pub fn bilinear_sample(data: &[f32], w: usize, h: usize, x: f32, y: f32) -> f32 {
    let x = x.clamp(0.0, (w.saturating_sub(1)) as f32);
    let y = y.clamp(0.0, (h.saturating_sub(1)) as f32);
    let x0 = x.floor() as usize;
    let y0 = y.floor() as usize;
    let x1 = (x0 + 1).min(w - 1);
    let y1 = (y0 + 1).min(h - 1);
    let fx = x - x0 as f32;
    let fy = y - y0 as f32;

    let v00 = data[y0 * w + x0];
    let v10 = data[y0 * w + x1];
    let v01 = data[y1 * w + x0];
    let v11 = data[y1 * w + x1];

    let top = v00 + (v10 - v00) * fx;
    let bot = v01 + (v11 - v01) * fx;
    top + (bot - top) * fy
}

/// Separable 2D Gaussian blur on a float image buffer.
pub fn gaussian_blur(src: &[f32], w: usize, h: usize, sigma: f32) -> Vec<f32> {
    if sigma <= 0.05 || w == 0 || h == 0 {
        return src.to_vec();
    }
    let radius = (sigma * 3.0).ceil() as isize;
    let ksize = (radius * 2 + 1) as usize;
    let mut kernel = vec![0.0f32; ksize];
    let inv_2s2 = 1.0 / (2.0 * sigma * sigma);
    let mut sum = 0.0f32;
    for i in -radius..=radius {
        let val = (-(i * i) as f32 * inv_2s2).exp();
        kernel[(i + radius) as usize] = val;
        sum += val;
    }
    for v in &mut kernel {
        *v /= sum;
    }

    // Horizontal pass
    let mut tmp = vec![0.0f32; w * h];
    let wi = w as isize;
    let hi = h as isize;
    for y in 0..h {
        let row = y * w;
        for x in 0..w {
            let mut acc = 0.0f32;
            for k in -radius..=radius {
                let sx = (x as isize + k).clamp(0, wi - 1) as usize;
                acc += src[row + sx] * kernel[(k + radius) as usize];
            }
            tmp[row + x] = acc;
        }
    }

    // Vertical pass
    let mut dst = vec![0.0f32; w * h];
    for y in 0..h {
        for x in 0..w {
            let mut acc = 0.0f32;
            for k in -radius..=radius {
                let sy = (y as isize + k).clamp(0, hi - 1) as usize;
                acc += tmp[sy * w + x] * kernel[(k + radius) as usize];
            }
            dst[y * w + x] = acc;
        }
    }
    dst
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pgm_roundtrip_with_comment() {
        let img = GrayImage::new(4, 3, (0..12).map(|i| i * 20).collect()).unwrap();
        let pgm = img.to_pgm();
        let decoded = GrayImage::from_pgm(&pgm).unwrap();
        assert_eq!(decoded, img);

        let mut with_comment = b"P5\n# CS9711 test frame\n4 3\n255\n".to_vec();
        with_comment.extend_from_slice(&img.pixels);
        assert_eq!(GrayImage::from_pgm(&with_comment).unwrap(), img);
    }

    #[test]
    fn blank_image_rejected_by_has_finger() {
        let blank = GrayImage::filled(68, 118, 220);
        assert!(!blank.has_finger());
        assert!(blank.quality_score() < 0.05);
    }

    #[test]
    fn synthetic_ridge_pattern_detected_as_finger() {
        let mut pixels = vec![0u8; 68 * 118];
        for y in 0..118 {
            for x in 0..68 {
                let ridge = ((x as f32 * 0.8 + y as f32 * 0.3).sin() * 90.0 + 128.0) as u8;
                pixels[y * 68 + x] = ridge;
            }
        }
        let img = GrayImage::new(68, 118, pixels).unwrap();
        assert!(img.has_finger());
        assert!(img.quality_score() > 0.6);
    }

    #[test]
    fn normalize_stretches_low_contrast_image() {
        let mut pixels = Vec::with_capacity(100);
        for i in 0..100 {
            pixels.push((100 + (i % 20)) as u8);
        }
        let img = GrayImage::new(10, 10, pixels).unwrap();
        let norm = img.normalize();
        let (lo, hi) = norm.min_max();
        assert!(lo <= 5 && hi >= 250, "expected full stretch, got ({lo}, {hi})");
    }

    #[test]
    fn local_contrast_enhance_preserves_dimensions_and_improves_contrast() {
        let mut pixels = vec![120u8; 40 * 40];
        for y in 0..40 {
            for x in 0..40 {
                let bg = (x as f32 / 40.0) * 140.0;
                let ridge = (x as f32 * 0.9).sin() * 8.0;
                pixels[y * 40 + x] = (bg + ridge).clamp(0.0, 255.0) as u8;
            }
        }
        let img = GrayImage::new(40, 40, pixels).unwrap();
        let enh = img.local_contrast_enhance(5);
        assert_eq!(enh.width, 40);
        assert_eq!(enh.height, 40);
        assert!(enh.gradient_energy() > img.gradient_energy());
    }
}
