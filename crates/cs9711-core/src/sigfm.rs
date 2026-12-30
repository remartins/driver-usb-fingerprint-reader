//! Pure-Rust SIGFM (SIFT-based Geometric Fingerprint Matcher).
//!
//! Zero OpenCV or C++ dependencies. Tailored for small 508 DPI capacitive
//! sensors such as the Chipsailing CS9711 (`68x118`):
//!
//! 1. Local contrast enhancement + 2x bilinear upscale to expose fine ridge structure.
//! 2. Multi-octave Difference-of-Gaussians (DoG) scale-space extrema detection
//!    with sub-pixel refinement and Hessian edge filtering.
//! 3. Dominant orientation histogram (36 bins) for rotation invariance.
//! 4. 128-dimensional L2-normalized SIFT descriptor quantized to `u8`.
//! 5. Lowe ratio matching (`0.75`) + pairwise length & rotation consistency scoring.

use std::f32::consts::PI;

use crate::image::{gaussian_blur, GrayImage};

const NUM_OCTAVES: usize = 3;
const SCALES_PER_OCTAVE: usize = 3;
const BASE_SIGMA: f32 = 1.6;
// Match OpenCV SIFT default sensitivity: 0.04 / nOctaveLayers ~= 0.013 (slightly lower for ridges)
const CONTRAST_THRESHOLD: f32 = 0.0085;
const EDGE_RATIO_THRESHOLD: f32 = 15.0;
const ORI_BINS: usize = 36;
const ORI_PEAK_RATIO: f32 = 0.80;
const DESC_LEN: usize = 128;
const MAX_KEYPOINTS: usize = 450;

pub const RATIO_TEST: f32 = 0.78;
pub const LENGTH_TOLERANCE: f32 = 0.08;
pub const ANGLE_TOLERANCE_RAD: f32 = 0.14; // ~8 degrees
pub const MIN_RAW_MATCHES: usize = 5;
pub const DEFAULT_MATCH_THRESHOLD: u32 = 15;

/// Single SIFT-style keypoint with its quantized 128-byte descriptor.
#[derive(Debug, Clone, PartialEq)]
pub struct Keypoint {
    pub x: f32,
    pub y: f32,
    pub scale: f32,
    pub angle: f32,
    pub response: f32,
    pub descriptor: [u8; DESC_LEN],
}

/// Extracted fingerprint feature set.
#[derive(Debug, Clone, PartialEq)]
pub struct SigfmInfo {
    pub width: u16,
    pub height: u16,
    pub keypoints: Vec<Keypoint>,
}

impl SigfmInfo {
    pub fn keypoint_count(&self) -> usize {
        self.keypoints.len()
    }
}

/// Extract SIGFM keypoints and 128-dim descriptors from a grayscale image.
pub fn extract(img: &GrayImage) -> SigfmInfo {
    if img.width < 12 || img.height < 12 {
        return SigfmInfo {
            width: img.width as u16,
            height: img.height as u16,
            keypoints: Vec::new(),
        };
    }

    // Local contrast enhancement stabilizes dry/faint presses on capacitive sensors.
    let enhanced = img.local_contrast_enhance(6);

    // 2x upscale improves keypoint count and sub-pixel localization on 68x118 images.
    let upscale = if img.width <= 128 && img.height <= 160 {
        2usize
    } else {
        1usize
    };
    let mut base_w = img.width * upscale;
    let mut base_h = img.height * upscale;
    let raw_f32 = enhanced.resize_to_f32(base_w, base_h);
    let mut octave_base = gaussian_blur(&raw_f32, base_w, base_h, BASE_SIGMA);

    let k = 2.0f32.powf(1.0 / SCALES_PER_OCTAVE as f32);
    let images_per_octave = SCALES_PER_OCTAVE + 3;
    let mut sigmas = vec![0.0f32; images_per_octave];
    sigmas[0] = BASE_SIGMA;
    for s in 1..images_per_octave {
        let prev = BASE_SIGMA * k.powi((s - 1) as i32);
        let total = prev * k;
        sigmas[s] = (total * total - prev * prev).max(0.01).sqrt();
    }

    let edge_limit = ((EDGE_RATIO_THRESHOLD + 1.0) * (EDGE_RATIO_THRESHOLD + 1.0))
        / EDGE_RATIO_THRESHOLD;
    let mut keypoints = Vec::new();

    for octave in 0..NUM_OCTAVES {
        if base_w < 16 || base_h < 16 {
            break;
        }

        // Build Gaussian stack for this octave
        let mut gauss = Vec::with_capacity(images_per_octave);
        gauss.push(octave_base);
        for s in 1..images_per_octave {
            let blurred = gaussian_blur(&gauss[s - 1], base_w, base_h, sigmas[s]);
            gauss.push(blurred);
        }

        // Difference-of-Gaussians stack
        let mut dogs = Vec::with_capacity(images_per_octave - 1);
        for s in 0..images_per_octave - 1 {
            let mut diff = vec![0.0f32; base_w * base_h];
            for i in 0..diff.len() {
                diff[i] = gauss[s + 1][i] - gauss[s][i];
            }
            dogs.push(diff);
        }

        // Precompute gradients for each inner Gaussian level
        let grads: Vec<Vec<(f32, f32)>> = gauss[1..=SCALES_PER_OCTAVE]
            .iter()
            .map(|g| compute_gradients(g, base_w, base_h))
            .collect();

        let octave_scale = (1u32 << octave) as f32 / (upscale as f32);

        for s in 1..=SCALES_PER_OCTAVE {
            let prev = &dogs[s - 1];
            let curr = &dogs[s];
            let next = &dogs[s + 1];
            let grad = &grads[s - 1];
            let sigma_oct = BASE_SIGMA * k.powi(s as i32);

            for y in 2..base_h - 2 {
                for x in 2..base_w - 2 {
                    let idx = y * base_w + x;
                    let v = curr[idx];
                    if v.abs() < CONTRAST_THRESHOLD * 0.6 {
                        continue;
                    }
                    if !is_extremum(prev, curr, next, base_w, x, y, v) {
                        continue;
                    }

                    // Refine (x, y) via 2D Hessian/gradient step
                    let dx = 0.5 * (curr[idx + 1] - curr[idx - 1]);
                    let dy = 0.5 * (curr[idx + base_w] - curr[idx - base_w]);
                    let dxx = curr[idx + 1] + curr[idx - 1] - 2.0 * v;
                    let dyy = curr[idx + base_w] + curr[idx - base_w] - 2.0 * v;
                    let dxy = 0.25
                        * (curr[idx + base_w + 1]
                            - curr[idx + base_w - 1]
                            - curr[idx - base_w + 1]
                            + curr[idx - base_w - 1]);

                    let tr = dxx + dyy;
                    let det = dxx * dyy - dxy * dxy;
                    if det <= 1e-8 || (tr * tr) / det >= edge_limit {
                        continue;
                    }

                    let inv_det = 1.0 / det;
                    let ox = -(dyy * dx - dxy * dy) * inv_det;
                    let oy = -(-dxy * dx + dxx * dy) * inv_det;
                    let (rx, ry, resp) = if ox.abs() < 0.75 && oy.abs() < 0.75 {
                        (x as f32 + ox, y as f32 + oy, (v + 0.5 * (dx * ox + dy * oy)).abs())
                    } else {
                        (x as f32, y as f32, v.abs())
                    };
                    if resp < CONTRAST_THRESHOLD {
                        continue;
                    }

                    let angles = assign_orientations(grad, base_w, base_h, rx, ry, sigma_oct);
                    for angle in angles {
                        let desc = compute_descriptor(grad, base_w, base_h, rx, ry, sigma_oct, angle);
                        keypoints.push(Keypoint {
                            x: rx * octave_scale,
                            y: ry * octave_scale,
                            scale: sigma_oct * octave_scale,
                            angle,
                            response: resp,
                            descriptor: desc,
                        });
                    }
                }
            }
        }

        // Next octave starts from 2x downsampled level `SCALES_PER_OCTAVE`
        let next_w = base_w / 2;
        let next_h = base_h / 2;
        let src_next = &gauss[SCALES_PER_OCTAVE];
        let mut next_base = vec![0.0f32; next_w * next_h];
        for y in 0..next_h {
            for x in 0..next_w {
                next_base[y * next_w + x] = src_next[(y * 2) * base_w + (x * 2)];
            }
        }
        octave_base = next_base;
        base_w = next_w;
        base_h = next_h;
    }

    // Keep the strongest MAX_KEYPOINTS responses for bounded template size & speed.
    if keypoints.len() > MAX_KEYPOINTS {
        keypoints.sort_by(|a, b| b.response.total_cmp(&a.response));
        keypoints.truncate(MAX_KEYPOINTS);
    }

    SigfmInfo {
        width: img.width as u16,
        height: img.height as u16,
        keypoints,
    }
}

/// Compute a geometric consistency match score between `probe` and `enrolled`.
///
/// Higher is better; `0` means rejected.
pub fn match_score(probe: &SigfmInfo, enrolled: &SigfmInfo) -> u32 {
    if probe.keypoints.len() < MIN_RAW_MATCHES || enrolled.keypoints.len() < MIN_RAW_MATCHES {
        return 0;
    }

    // 1. Lowe's ratio test for putative matches
    let mut matches: Vec<((f32, f32), (f32, f32))> = Vec::new();
    let ratio_sq = RATIO_TEST * RATIO_TEST;

    for kp_p in &probe.keypoints {
        let mut best_d = u32::MAX;
        let mut second_d = u32::MAX;
        let mut best_idx = 0usize;

        for (j, kp_e) in enrolled.keypoints.iter().enumerate() {
            let d = l2_sq_u8(&kp_p.descriptor, &kp_e.descriptor);
            if d < best_d {
                second_d = best_d;
                best_d = d;
                best_idx = j;
            } else if d < second_d {
                second_d = d;
            }
        }

        if second_d > 0 && (best_d as f32) < ratio_sq * (second_d as f32) {
            let kp_e = &enrolled.keypoints[best_idx];
            // Deduplicate near-identical matches
            let dup = matches.iter().any(|&(p1, p2)| {
                (p1.0 - kp_p.x).abs() < 0.5
                    && (p1.1 - kp_p.y).abs() < 0.5
                    && (p2.0 - kp_e.x).abs() < 0.5
                    && (p2.1 - kp_e.y).abs() < 0.5
            });
            if !dup {
                matches.push(((kp_p.x, kp_p.y), (kp_e.x, kp_e.y)));
            }
        }
    }

    if matches.len() < MIN_RAW_MATCHES {
        return 0;
    }

    // Cap putative matches if unusually huge to keep O(n^2) fast
    if matches.len() > 140 {
        matches.truncate(140);
    }

    // 2. Pairwise relative length & rotation consistency (improved over sigfm.cpp
    //    to avoid asin/acos wrap-around NaN bugs near 0 / pi).
    let mut consistent_angles: Vec<f32> = Vec::new();

    for i in 0..matches.len() {
        let (p1, q1) = matches[i];
        for j in (i + 1)..matches.len() {
            let (p2, q2) = matches[j];

            let v1x = p1.0 - p2.0;
            let v1y = p1.1 - p2.1;
            let v2x = q1.0 - q2.0;
            let v2y = q1.1 - q2.1;

            let l1 = (v1x * v1x + v1y * v1y).sqrt();
            let l2 = (v2x * v2x + v2y * v2y).sqrt();
            if l1 < 4.0 || l2 < 4.0 {
                continue;
            }

            let min_l = l1.min(l2);
            let max_l = l1.max(l2);
            if 1.0 - min_l / max_l <= LENGTH_TOLERANCE {
                let dot = v1x * v2x + v1y * v2y;
                let cross = v1x * v2y - v1y * v2x;
                consistent_angles.push(cross.atan2(dot));
            }
        }
    }

    if consistent_angles.len() < MIN_RAW_MATCHES {
        return 0;
    }

    // Find the largest rotation-consistent cluster using a circular angular window.
    consistent_angles.sort_by(|a, b| a.total_cmp(b));
    let n = consistent_angles.len();
    let mut extended = Vec::with_capacity(n * 2);
    extended.extend_from_slice(&consistent_angles);
    for &a in &consistent_angles {
        extended.push(a + 2.0 * PI);
    }

    let mut best_cluster = 0usize;
    let mut right = 0usize;
    for left in 0..n {
        let limit = extended[left] + ANGLE_TOLERANCE_RAD;
        while right < left + n && extended[right] <= limit {
            right += 1;
        }
        let size = right - left;
        if size > best_cluster {
            best_cluster = size;
        }
    }

    // Return pair count equivalent to SIGFM score (C(k,2) or cluster size).
    best_cluster as u32
}

#[inline]
fn l2_sq_u8(a: &[u8; DESC_LEN], b: &[u8; DESC_LEN]) -> u32 {
    let mut sum = 0u32;
    for i in 0..DESC_LEN {
        let d = a[i] as i32 - b[i] as i32;
        sum += (d * d) as u32;
    }
    sum
}

fn is_extremum(
    prev: &[f32],
    curr: &[f32],
    next: &[f32],
    w: usize,
    x: usize,
    y: usize,
    val: f32,
) -> bool {
    let is_max = val > 0.0;
    for dy in -1isize..=1 {
        let row = ((y as isize + dy) as usize) * w;
        for dx in -1isize..=1 {
            let idx = row + (x as isize + dx) as usize;
            if is_max {
                if prev[idx] >= val || next[idx] >= val {
                    return false;
                }
                if (dx != 0 || dy != 0) && curr[idx] >= val {
                    return false;
                }
            } else {
                if prev[idx] <= val || next[idx] <= val {
                    return false;
                }
                if (dx != 0 || dy != 0) && curr[idx] <= val {
                    return false;
                }
            }
        }
    }
    true
}

fn compute_gradients(img: &[f32], w: usize, h: usize) -> Vec<(f32, f32)> {
    let mut out = vec![(0.0f32, 0.0f32); w * h];
    for y in 1..h - 1 {
        let row = y * w;
        for x in 1..w - 1 {
            let gx = 0.5 * (img[row + x + 1] - img[row + x - 1]);
            let gy = 0.5 * (img[row + w + x] - img[row - w + x]);
            let mag = (gx * gx + gy * gy).sqrt();
            let ang = gy.atan2(gx);
            out[row + x] = (mag, ang);
        }
    }
    out
}

fn assign_orientations(
    grad: &[(f32, f32)],
    w: usize,
    h: usize,
    kx: f32,
    ky: f32,
    sigma: f32,
) -> Vec<f32> {
    let mut hist = [0.0f32; ORI_BINS];
    let win_sigma = 1.5 * sigma;
    let radius = (3.0 * win_sigma).round() as isize;
    let inv_2s2 = 1.0 / (2.0 * win_sigma * win_sigma);
    let cx = kx.round() as isize;
    let cy = ky.round() as isize;

    for dy in -radius..=radius {
        let y = cy + dy;
        if y <= 0 || y >= (h - 1) as isize {
            continue;
        }
        for dx in -radius..=radius {
            let x = cx + dx;
            if x <= 0 || x >= (w - 1) as isize {
                continue;
            }
            let (mag, ang) = grad[y as usize * w + x as usize];
            let weight = (-((dx * dx + dy * dy) as f32) * inv_2s2).exp();
            let norm_ang = (ang + 2.0 * PI) % (2.0 * PI);
            let bin = ((norm_ang / (2.0 * PI)) * ORI_BINS as f32).floor() as usize % ORI_BINS;
            hist[bin] += mag * weight;
        }
    }

    // Smooth orientation histogram twice
    for _ in 0..2 {
        let prev = hist;
        for i in 0..ORI_BINS {
            let l = prev[(i + ORI_BINS - 1) % ORI_BINS];
            let r = prev[(i + 1) % ORI_BINS];
            hist[i] = 0.25 * l + 0.5 * prev[i] + 0.25 * r;
        }
    }

    let max_val = hist.iter().copied().fold(0.0f32, f32::max);
    if max_val <= 1e-6 {
        return Vec::new();
    }

    let mut orientations = Vec::new();
    for i in 0..ORI_BINS {
        let l = hist[(i + ORI_BINS - 1) % ORI_BINS];
        let c = hist[i];
        let r = hist[(i + 1) % ORI_BINS];
        if c >= max_val * ORI_PEAK_RATIO && c >= l && c >= r {
            let denom = l - 2.0 * c + r;
            let offset = if denom.abs() > 1e-6 {
                0.5 * (l - r) / denom
            } else {
                0.0
            };
            let bin_f = (i as f32 + 0.5 + offset).rem_euclid(ORI_BINS as f32);
            let ang = bin_f * (2.0 * PI / ORI_BINS as f32);
            orientations.push(ang);
            if orientations.len() >= 2 {
                break;
            }
        }
    }
    orientations
}

fn compute_descriptor(
    grad: &[(f32, f32)],
    w: usize,
    h: usize,
    kx: f32,
    ky: f32,
    sigma: f32,
    angle: f32,
) -> [u8; DESC_LEN] {
    let mut desc = [0.0f32; DESC_LEN];
    let hist_w = 3.0 * sigma;
    let radius = (hist_w * 2.0f32.sqrt() * 2.5).round() as isize;
    let cos_t = angle.cos();
    let sin_t = angle.sin();
    let inv_w = 1.0 / hist_w;
    let inv_2s2 = 1.0 / (2.0 * 2.0 * 2.0); // sigma = half descriptor width (2 cells)

    let cx = kx.round() as isize;
    let cy = ky.round() as isize;

    for dy in -radius..=radius {
        let y = cy + dy;
        if y <= 0 || y >= (h - 1) as isize {
            continue;
        }
        for dx in -radius..=radius {
            let x = cx + dx;
            if x <= 0 || x >= (w - 1) as isize {
                continue;
            }

            let rx = (cos_t * dx as f32 + sin_t * dy as f32) * inv_w;
            let ry = (-sin_t * dx as f32 + cos_t * dy as f32) * inv_w;
            let rbin = ry + 1.5;
            let cbin = rx + 1.5;
            if rbin <= -1.0 || rbin >= 4.0 || cbin <= -1.0 || cbin >= 4.0 {
                continue;
            }

            let (mag, ang) = grad[y as usize * w + x as usize];
            let weight = (-(rx * rx + ry * ry) * inv_2s2).exp() * mag;
            let rel_ang = (ang - angle).rem_euclid(2.0 * PI);
            let obin = rel_ang * (8.0 / (2.0 * PI));

            let r0 = rbin.floor() as isize;
            let c0 = cbin.floor() as isize;
            let o0 = obin.floor() as isize;
            let dr = rbin - r0 as f32;
            let dc = cbin - c0 as f32;
            let do_ = obin - o0 as f32;

            for ri in 0..=1 {
                let rr = r0 + ri;
                if !(0..4).contains(&rr) {
                    continue;
                }
                let wr = if ri == 0 { 1.0 - dr } else { dr };
                for ci in 0..=1 {
                    let cc = c0 + ci;
                    if !(0..4).contains(&cc) {
                        continue;
                    }
                    let wc = if ci == 0 { 1.0 - dc } else { dc };
                    for oi in 0..=1 {
                        let oo = (o0 + oi).rem_euclid(8) as usize;
                        let wo = if oi == 0 { 1.0 - do_ } else { do_ };
                        let idx = (rr as usize * 4 + cc as usize) * 8 + oo;
                        desc[idx] += weight * wr * wc * wo;
                    }
                }
            }
        }
    }

    // L2 normalize -> clamp at 0.2 -> renormalize -> quantize to [0, 255]
    let norm = desc.iter().map(|v| v * v).sum::<f32>().sqrt();
    if norm > 1e-6 {
        let inv = 1.0 / norm;
        for v in &mut desc {
            *v = (*v * inv).min(0.2);
        }
        let norm2 = desc.iter().map(|v| v * v).sum::<f32>().sqrt();
        if norm2 > 1e-6 {
            let inv2 = 1.0 / norm2;
            for v in &mut desc {
                *v *= inv2;
            }
        }
    }

    let mut out = [0u8; DESC_LEN];
    for i in 0..DESC_LEN {
        out[i] = (desc[i] * 512.0).round().clamp(0.0, 255.0) as u8;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic_fingerprint(w: usize, h: usize, seed: f32) -> GrayImage {
        let mut pixels = vec![0u8; w * h];
        for y in 0..h {
            for x in 0..w {
                let fx = (x as f32 - w as f32 * 0.5) / 10.0;
                let fy = (y as f32 - h as f32 * 0.5) / 12.0;
                let r = (fx * fx + fy * fy).sqrt();
                let theta = fy.atan2(fx);
                let whorl = (r * (6.5 + seed * 0.8) + seed * theta + 1.1 * (fx * (1.7 + seed * 0.3)).sin()).sin();
                // Seed-dependent pore/ending frequencies so distinct seeds form distinct prints
                let f1 = 0.55 + seed * 0.17;
                let f2 = 0.67 + seed * 0.11;
                let f3 = 1.05 + seed * 0.23;
                let h1 = (x as f32 * f1 + seed * 3.1).sin() * (y as f32 * f2 - seed * 2.3).cos() * 0.55;
                let h2 = (x as f32 * f3 - y as f32 * (0.49 + seed * 0.09) + seed * 1.7).sin() * 0.45;
                let v = ((whorl * 0.6 + h1 + h2) * 72.0 + 128.0).clamp(0.0, 255.0) as u8;
                pixels[y * w + x] = v;
            }
        }
        GrayImage::new(w, h, pixels).unwrap()
    }

    #[test]
    fn identical_fingerprint_scores_very_high() {
        let img = synthetic_fingerprint(68, 118, 1.0);
        let info = extract(&img);
        assert!(
            info.keypoint_count() >= 15,
            "expected >=15 keypoints, got {}",
            info.keypoint_count()
        );
        // Self-match with Lowe ratio would compare identical descriptors against
        // second nearest neighbor; compare against a lightly translated copy instead.
        let shifted = img.rotate_and_translate(0.0, 2.5, -3.0);
        let info_s = extract(&shifted);
        let score = match_score(&info_s, &info);
        assert!(
            score >= DEFAULT_MATCH_THRESHOLD,
            "shifted same print should match (score={score}, kp1={}, kp2={})",
            info.keypoint_count(),
            info_s.keypoint_count()
        );
    }

    #[test]
    fn rotated_fingerprint_matches() {
        let img = synthetic_fingerprint(68, 118, 1.0);
        let rot = img.rotate_and_translate(0.26, 1.5, -1.5); // ~15 degrees
        let s = match_score(&extract(&rot), &extract(&img));
        assert!(
            s >= DEFAULT_MATCH_THRESHOLD,
            "rotated same print should match, got score={s}"
        );
    }

    #[test]
    fn different_fingerprints_are_rejected() {
        let a = synthetic_fingerprint(68, 118, 1.0);
        let b = synthetic_fingerprint(68, 118, 4.7);
        let s = match_score(&extract(&b), &extract(&a));
        assert!(
            s < DEFAULT_MATCH_THRESHOLD,
            "different prints must be rejected, got score={s}"
        );
    }

    #[test]
    fn blank_image_yields_zero_matches() {
        let blank = GrayImage::filled(68, 118, 255);
        let a = synthetic_fingerprint(68, 118, 1.0);
        let info_blank = extract(&blank);
        assert_eq!(info_blank.keypoint_count(), 0);
        assert_eq!(match_score(&info_blank, &extract(&a)), 0);
    }
}
